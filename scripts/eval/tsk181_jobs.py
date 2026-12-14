#!/usr/bin/env python3
"""TSK-181: 本番の評価の理想通信の run を，待ち行列（job_queue.py）から 1 本ずつ回す。

スイート（run 名は run_sweep.Job.name と同じ形。方式は ``v2``＝提案，``v2-noyield-pos``＝協調減速なし）::

    env5          提案。run_sweep の proposed スイートの 385 本（4 環境 × Q1500〜4000 × f0.2・0.4・0.6 × seed 1〜5
                  ＋ 封鎖付き straight × Q1500〜3500 × seed 1〜5）
    env5-noyield  協調減速なし。同じ 385 本（run_tsk128_noyield.py と同じ）
    obstacle7     封鎖を重ねた 7 条件 × 2 方式の 1,260 本（run_tsk165_obstacle.py と同じ）
    realjct       実在の JCT 3 か所 × Q3000〜5500 × f0.2・0.4・0.6 × seed 1〜5 × 2 方式の 540 本

条件はどれも，評価に使う版のコード（run_sweep・run_tsk128_noyield・run_tsk165_obstacle の定数）から作る。

使い方（リポジトリ直下から）::

    # 実行リスト（ideal_<スイート>.txt と，全部を seed 1 から順に並べた ideal_all.txt）
    uv run python scripts/eval/tsk181_jobs.py lists --out <リストの置き場所>
    # 1 本を回す（待ち行列のリストの 1 行。済んだ run は飛ばす）
    uv run python scripts/eval/tsk181_jobs.py run --suite env5 --name v2__merge__Q3000__f0.4__s1 --out <出力>/env5
    # <出力>/runs/*.json から <出力>/manifest.json を作る（aggregate.py が読む形）
    uv run python scripts/eval/tsk181_jobs.py manifest --suite env5 --out <出力>/env5

出力（``--out``）::

    raw/<名前>.csv（と sidecar）・logs/<名前>.log   run_sweep と同じ
    runs/<名前>.json   run ごとの記録（状態・秒・版の sha・未コミットの有無・SUMO の版・マシン）。
                       多くの run が同時に manifest.json を書き換えないよう，run ごとに分けて書く
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from dataclasses import asdict
import json
import os
from pathlib import Path
import shlex
import sys
from typing import ClassVar

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import run_sweep as rs  # noqa: E402
import run_tsk128_noyield as noyield  # noqa: E402
import run_tsk165_obstacle as obstacle  # noqa: E402

PER_RUN_TIMEOUT_S = (
    7200  # 実在の JCT の Q5500 は混んだ lab-desktop で 1 本 30 分ほど（12/11）。run_sweep の 1800 s では足りない
)
REALJCT_ENVS = ["hakozaki", "itabashi", "kosuge"]
REALJCT_Q = [3000, 3500, 4000, 4500, 5000, 5500]  # センサスのピーク（区間 3,900〜4,800 台/h）に合わせた（12/11）
SEEDS = [1, 2, 3, 4, 5]
# 同じ seed の中で先に回すスイート（1 本が長いものから）
SUITE_ORDER = ["realjct", "obstacle7", "env5-noyield", "env5"]
EXPECTED = {"env5": 385, "env5-noyield": 385, "obstacle7": 1260, "realjct": 540}


class Suites:
    """スイートの名前から，その run（SetJob）を作る。"""

    @staticmethod
    def env5() -> list[noyield.SetJob]:
        return [
            noyield.SetJob(
                method=j.method, scenario=j.scenario, env=j.env, q=j.q, f=j.f, seed=j.seed, obstacle=j.obstacle
            )
            for j in rs.build_jobs("proposed", quick=False)
        ]

    @staticmethod
    def env5_noyield() -> list[noyield.SetJob]:
        return noyield.build_jobs(quick=False)

    @staticmethod
    def obstacle7() -> list[noyield.SetJob]:
        return obstacle.build_jobs(
            smoke=False, cids=[c.cid for c in obstacle.CONDITIONS], methods=list(obstacle.METHODS)
        )

    @staticmethod
    def realjct() -> list[noyield.SetJob]:
        return [
            noyield.SetJob(method=method, scenario=env, env=env, q=q, f=f, seed=s, set_spec=set_spec)
            for env in REALJCT_ENVS
            for method, set_spec in obstacle.METHODS.items()
            for q in REALJCT_Q
            for f in rs.F_FULL
            for s in SEEDS
        ]

    BUILDERS: ClassVar[dict[str, Callable[[], list[noyield.SetJob]]]] = {
        "env5": env5,
        "env5-noyield": env5_noyield,
        "obstacle7": obstacle7,
        "realjct": realjct,
    }

    @classmethod
    def build(cls, suite: str) -> list[noyield.SetJob]:
        if suite not in cls.BUILDERS:
            raise ValueError(f"未知のスイートです（期待: {list(cls.BUILDERS)}，受け取り: {suite!r}）")
        return cls.BUILDERS[suite]()

    @classmethod
    def find(cls, suite: str, name: str) -> noyield.SetJob:
        for job in cls.build(suite):
            if job.name == name:
                return job
        raise ValueError(f"スイート {suite} に run {name!r} がありません")


def write_lists(out: Path, allow_partial: bool) -> None:
    """スイートごとの実行リストと，seed 1 から順に全部を並べた ideal_all.txt を書く。"""
    out.mkdir(parents=True, exist_ok=True)
    rows: list[tuple[tuple[int, int, int, float, str], str]] = []
    for suite in SUITE_ORDER:
        jobs = Suites.build(suite)
        if len(jobs) != EXPECTED[suite] and not allow_partial:
            raise SystemExit(
                f"{suite} の本数が想定と違います（期待: {EXPECTED[suite]}，受け取り: {len(jobs)}）。"
                "EVAL_SEEDS などで絞っているなら --allow-partial を付ける"
            )
        lines = []
        for j in jobs:
            line = (
                'cd "$EVAL_TREE" && .venv/bin/python scripts/eval/tsk181_jobs.py run '
                f'--suite {suite} --name {shlex.quote(j.name)} --out "$OUT_ROOT/ideal/{suite}"'
            )
            key = (j.seed, SUITE_ORDER.index(suite), -j.q, -j.f, j.name)
            lines.append((key, line))
        lines.sort()
        (out / f"ideal_{suite}.txt").write_text("".join(line + "\n" for _, line in lines))
        rows.extend(lines)
        print(f"{suite}: {len(lines)} 本 → {out / f'ideal_{suite}.txt'}")
    rows.sort()
    (out / "ideal_all.txt").write_text("".join(line + "\n" for _, line in rows))
    print(
        f"全部: {len(rows)} 本 → {out / 'ideal_all.txt'}（seed 1 から順。同じ seed の中は {SUITE_ORDER} の順，Q の大きい方から）"
    )


def run_one(suite: str, name: str, out: Path, timeout: int) -> int:
    """1 本を回し，runs/<名前>.json に記録する。済んだ run（CSV にデータ行がある）は飛ばす。"""
    if "SUMO_HOME" not in os.environ:
        raise SystemExit("SUMO_HOME が未設定です。SUMO を有効化してから実行してください。")
    job = Suites.find(suite, name)
    rs.RAW_DIR = out / "raw"
    rs.LOG_DIR = out / "logs"
    rs.PER_RUN_TIMEOUT_S = timeout
    runs_dir = out / "runs"
    for d in (rs.RAW_DIR, rs.LOG_DIR, runs_dir):
        d.mkdir(parents=True, exist_ok=True)
    record = runs_dir / f"{name}.json"
    result = rs.run_job(job, force=False)
    if result.status == "skipped" and record.exists():
        print(f"skip {name}")
        return 0
    data = asdict(result)
    data.update(name=result.name, suite=suite, metadata=rs.collect_metadata())
    tmp = record.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1))
    tmp.replace(record)
    dur = f"{result.duration_s:.0f}s" if result.duration_s is not None else "-"
    print(f"{result.status} {name} ({dur})")
    return 0 if result.status in ("ok", "skipped") else 1


def write_manifest(suite: str, out: Path) -> None:
    """runs/*.json をまとめて manifest.json にする（aggregate.py が読む形。jobs の各要素は run_sweep と同じ列）。"""
    records = [json.loads(p.read_text()) for p in sorted((out / "runs").glob("*.json"))]
    if not records:
        raise SystemExit(f"run の記録がありません（期待: {out / 'runs'}/*.json）")
    commits = sorted({r["metadata"]["git_commit"] for r in records})
    dirty = sum(1 for r in records if r["metadata"]["git_dirty"])
    manifest = {
        "suite": f"tsk181-{suite}",
        "quick": False,
        "total_jobs": len(records),
        "elapsed_s": None,
        "raw_dir": str(out / "raw"),
        "metadata": records[0]["metadata"] | {"git_commits": commits, "dirty_runs": dirty},
        "jobs": [{k: v for k, v in r.items() if k != "metadata"} for r in records],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1))
    bad = [r["name"] for r in records if r["status"] not in ("ok", "skipped")]
    print(f"manifest: {len(records)} 本（版 {commits}，未コミットのまま回した run {dirty}，失敗 {len(bad)}）")
    if len(commits) > 1 or dirty:
        print("注意: 版が 1 つでないか，未コミットのまま回した run があります。本番の結果には使わない（評価運用SOP）")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    li = sub.add_parser("lists", help="実行リストを書く")
    li.add_argument("--out", type=Path, required=True)
    li.add_argument("--allow-partial", action="store_true", help="本数が想定と違っても書く（EVAL_SEEDS で絞ったとき）")
    ru = sub.add_parser("run", help="1 本を回す")
    ru.add_argument("--suite", required=True, choices=list(Suites.BUILDERS))
    ru.add_argument("--name", required=True)
    ru.add_argument("--out", type=Path, required=True)
    ru.add_argument("--timeout", type=int, default=PER_RUN_TIMEOUT_S)
    ma = sub.add_parser("manifest", help="manifest.json を作る")
    ma.add_argument("--suite", required=True, choices=list(Suites.BUILDERS))
    ma.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if args.cmd == "lists":
        write_lists(args.out, args.allow_partial)
    elif args.cmd == "run":
        sys.exit(run_one(args.suite, args.name, args.out.expanduser(), args.timeout))
    else:
        write_manifest(args.suite, args.out.expanduser())


if __name__ == "__main__":
    main()
