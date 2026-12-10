#!/usr/bin/env python3
"""TSK-165: 合流・分流の環境に突発の封鎖（``--obstacle``）を重ねた 7 条件を、提案と v2-noyield-pos の 2 方式で回す。

条件（``lane,pos,time``。時刻はどれも 60 s。位置は区間の始端からの距離。区間の終端より先は、その車線が続く
次の edge の上）::

    c1 diverge lane 0・200 m   出口車線
    c2 diverge lane 1・200 m   中央車線
    c3 merge   lane 1・250 m   合流先の車線（加速車線の終わり 240 m の 10 m 先。後ろの本線の右側の車線の上）
    c4 merge   lane 2・200 m   本線の内側の車線
    c5 weave   lane 0・150 m   補助車線
    c6 weave   lane 1・200 m   補助車線の隣の本線車線
    c7 weave2  lane 1・300 m   下側の補助車線の隣の本線車線

グリッドは run_sweep.py の proposed スイートの 4 環境と同じ（Q1500〜4000 × f0.2・0.4・0.6 × seed1〜5 の 90 run）なので、
1 条件 1 方式 90 run、全体で 7 × 90 × 2 = 1,260 run。方式は ``v2``（提案）と ``v2-noyield-pos``
（``--set COOP_YIELD=0,POSITION_ORDER=1``。run_tsk128_noyield.py と同じ変種）。

run_sweep.py の Job・run_job・write_manifest を使うが、出力先は ``scripts/eval/out/tsk165/``（``raw/``・``logs/``・
``manifest.json``）に分ける（本番スイートの ``out/raw``・``manifest.json`` と混ぜない）。

使い方（リポジトリ直下から）::

    uv run python scripts/eval/run_tsk165_obstacle.py --smoke --workers 14   # 各条件・各方式 1 run（Q3000・f0.4・seed 1）
    uv run python scripts/eval/run_tsk165_obstacle.py --workers 12           # 1,260 run（済んだ run は飛ばす）
    uv run python scripts/eval/run_tsk165_obstacle.py --conditions c3,c4 --methods v2 --dry-run
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
import os
from pathlib import Path
import shlex
import sys
import time

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import run_sweep as rs  # noqa: E402
from run_tsk128_noyield import METHOD as NOYIELD_METHOD  # noqa: E402
from run_tsk128_noyield import SET_SPEC as NOYIELD_SET_SPEC  # noqa: E402
from run_tsk128_noyield import SetJob  # noqa: E402

SUITE = "tsk165-obstacle-combo"
OUT_DIR = rs.OUT_DIR / "tsk165"
APPEAR_TIME = 60
SMOKE_Q = 3000
SMOKE_F = 0.4
SMOKE_SEED = 1


@dataclass(frozen=True)
class Condition:
    """封鎖を重ねる 1 条件（環境と、封鎖の車線・位置）。"""

    cid: str
    env: str
    lane: int
    pos: int

    @property
    def obstacle(self) -> str:
        """``--obstacle`` に渡す ``lane,pos,time``。"""
        return f"{self.lane},{self.pos},{APPEAR_TIME}"

    @property
    def scenario(self) -> str:
        """run 名と集計のラベル（同じ環境の別の車線の封鎖を分ける）。"""
        return f"{self.env}_obsL{self.lane}"


CONDITIONS = [
    Condition("c1", "diverge", 0, 200),
    Condition("c2", "diverge", 1, 200),
    Condition("c3", "merge", 1, 250),
    Condition("c4", "merge", 2, 200),
    Condition("c5", "weave", 0, 150),
    Condition("c6", "weave", 1, 200),
    Condition("c7", "weave2", 1, 300),
]
# 方式名 → ``--set``（提案は付けない）
METHODS: dict[str, str | None] = {"v2": None, NOYIELD_METHOD: NOYIELD_SET_SPEC}


def pick(values: str | None, allowed: list[str], what: str) -> list[str]:
    """カンマ区切りの指定を検証して返す（未指定なら全部）。"""
    if values is None:
        return allowed
    chosen = [v.strip() for v in values.split(",") if v.strip()]
    unknown = [v for v in chosen if v not in allowed]
    if unknown or not chosen:
        raise SystemExit(f"--{what} の値が不正です（指定可能: {','.join(allowed)}、受け取り: {values!r}）")
    return chosen


def build_jobs(
    smoke: bool,
    cids: list[str],
    methods: list[str],
    qs_pick: list[int] | None = None,
    fs_pick: list[float] | None = None,
) -> list[SetJob]:
    """条件 × 方式 × グリッドのジョブを作る。時間のかかる diverge が先に始まるよう、条件の順に並べる。

    ``qs_pick`` / ``fs_pick`` を渡すと、流入量・必須車線変更の比率をその値だけにする（None なら全部）。
    """
    qs = [SMOKE_Q] if smoke else (qs_pick or rs.Q_FULL)
    fs = [SMOKE_F] if smoke else (fs_pick or rs.F_FULL)
    seeds = [SMOKE_SEED] if smoke else rs.SEEDS_FULL
    jobs: list[SetJob] = []
    for cond in (c for c in CONDITIONS if c.cid in cids):
        for method in methods:
            for q in qs:
                for f in fs:
                    for s in seeds:
                        jobs.append(
                            SetJob(
                                method=method,
                                scenario=cond.scenario,
                                env=cond.env,
                                q=q,
                                f=f,
                                seed=s,
                                obstacle=cond.obstacle,
                                set_spec=METHODS[method],
                            )
                        )
    return jobs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument(
        "--smoke", action="store_true", help=f"各条件・各方式 1 run（Q{SMOKE_Q}・f{SMOKE_F}・seed {SMOKE_SEED}）"
    )
    ap.add_argument("--conditions", help="回す条件（例 c1,c3）。未指定なら c1〜c7")
    ap.add_argument("--methods", help=f"回す方式（例 v2）。未指定なら {','.join(METHODS)}")
    ap.add_argument("--q", help=f"回す流入量（例 3000）。未指定なら {','.join(map(str, rs.Q_FULL))}")
    ap.add_argument("--f", help=f"回す必須車線変更の比率（例 0.4）。未指定なら {','.join(map(str, rs.F_FULL))}")
    ap.add_argument("--force", action="store_true", help="既存 CSV を無視して再実行")
    ap.add_argument("--dry-run", action="store_true", help="ジョブ一覧だけ表示して終了")
    args = ap.parse_args()

    cids = pick(args.conditions, [c.cid for c in CONDITIONS], "conditions")
    methods = pick(args.methods, list(METHODS), "methods")
    qs_pick = [int(q) for q in pick(args.q, [str(q) for q in rs.Q_FULL], "q")] if args.q else None
    fs_pick = [float(f) for f in pick(args.f, [str(f) for f in rs.F_FULL], "f")] if args.f else None
    if "SUMO_HOME" not in os.environ and not args.dry_run:
        raise SystemExit("SUMO_HOME が未設定です。SUMO を有効化してから実行してください。")

    # 出力先を本番スイートと分ける（run_job・write_manifest は run_sweep のモジュール変数を見る）
    rs.RAW_DIR = OUT_DIR / "raw"
    rs.LOG_DIR = OUT_DIR / "logs"
    rs.MANIFEST = OUT_DIR / "manifest.json"

    jobs = build_jobs(args.smoke, cids, methods, qs_pick, fs_pick)
    print(
        f"[{SUITE}] jobs={len(jobs)} workers={args.workers} smoke={args.smoke} "
        f"conditions={','.join(cids)} methods={','.join(methods)} raw={rs.RAW_DIR}",
        flush=True,
    )
    print(f"[{SUITE}] example: {shlex.join(jobs[0].command())}", flush=True)
    if args.dry_run:
        for j in jobs:
            print(f"  {j.name}")
        return

    rs.RAW_DIR.mkdir(parents=True, exist_ok=True)
    rs.LOG_DIR.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    results: list[rs.Job] = []
    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        futs = [ex.submit(rs.run_job, j, args.force) for j in jobs]
        for i, fut in enumerate(as_completed(futs), 1):
            j = fut.result()
            results.append(j)
            dur = f"{j.duration_s:.1f}s" if j.duration_s is not None else "-"
            print(f"[{i}/{len(jobs)}] {j.status:7s} {j.name} ({dur})", flush=True)

    elapsed = time.time() - t0
    rs.write_manifest(results, suite=SUITE, quick=args.smoke, elapsed=elapsed)
    bad = [j for j in results if j.status not in ("ok", "skipped")]
    print(f"[{SUITE}] DONE ok={len(results) - len(bad)} bad={len(bad)} elapsed={elapsed:.0f}s", flush=True)
    for j in bad:
        print(f"  {j.status}: {j.name} log={j.log}", flush=True)


if __name__ == "__main__":
    main()
