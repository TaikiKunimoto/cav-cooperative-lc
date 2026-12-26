#!/usr/bin/env python3
"""TSK-181: 本番の評価の実行リストを書き，理想通信の run を待ち行列（job_queue.py）から 1 本ずつ回す。

理想通信のスイート（run 名は run_sweep.Job.name と同じ形。方式は ``v2``＝提案，``v2-noyield-pos``＝協調減速なし）::

    env5          提案。run_sweep の proposed スイートの 385 本（4 環境 × Q1500〜4000 × f0.2・0.4・0.6 × seed 1〜5
                  ＋ 封鎖付き straight × Q1500〜3500 × seed 1〜5）
    env5-noyield  協調減速なし。同じ 385 本（run_tsk128_noyield.py と同じ）
    obstacle7     封鎖を重ねた 7 条件 × 2 方式の 1,260 本（run_tsk165_obstacle.py と同じ）
    realjct       実在の JCT 3 か所 × Q3000〜5500 × f0.2・0.4・0.6 × seed 1〜5 × 2 方式の 540 本
    margin        分流と封鎖の要求の開始位置（ACTIVATION_MARGIN。既定 500 m）を 200・300・400・600 m に変えた run（TSK-191）。
                  --set ACTIVATION_MARGIN=値 で回す（合流・織り込みの開始位置は変わらない）。方式は v2-am<値>・v2-noyield-pos-am<値>。
                  値ごとに C1〜C7（obstacle7 と同じ格子）と封鎖付き straight（env5 と同じ格子），500 m より小さい値は分流 E1 も
                  （分流は 500 m より前に要求を出さない作りなので，600 m では変わらない）。seed 1〜3 の 3,468 本を ideal_margin.txt に，
                  seed 4〜5 の 2,312 本を ideal_margin-s45.txt に書く（12/15 本人: まず seed 1〜3，時間が取れたら 4〜5）
    env5-clc      車の動きの式を CLC（Zheng ら 2020）に合わせた版（TSK-175）。env5 と同じ格子 × 2 方式の 770 本。方式は
                  v2-clc（--set CLC_MOTION=1）と v2-clc-noyield-pos（--set CLC_MOTION=1,COOP_YIELD=0,POSITION_ORDER=1）
    realjct-clc   同じ 2 方式で realjct と同じ格子の 540 本
                  （CLC の 2 つは ideal_all.txt に入れず，ideal_env5-clc.txt・ideal_realjct-clc.txt に書く）

通信の評価のリスト（1 行が run_ns3_job.sh・run_stat_job.sh の 1 run。12/14 に決めた条件。TSK-144 の make_job_lists.py を移した）::

    ns3_proposed  ns-3・提案（385）。理想通信の env5 と同じ格子
    ns3_noyield   ns-3・協調減速なし（385）。同じ格子に --set COOP_YIELD=0,POSITION_ORDER=1
    ns3_main      上の 2 つを合わせて seed 1 から順に並べたもの（770）。待ち行列にはこちらを渡す
    ns3_cam       ns-3・全車に CAM 300 B・10 Hz（30）。5 場面 × Q3000・4000（封鎖は 3500）× f0.4 × seed 1〜3。合流 Q4000 が先頭
    ns3_realjct   ns-3・実在の JCT（3）。箱崎・板橋・小菅 × Q4500 × f0.4 × seed 1，予備のノード 400
    stat_tc       理想通信で Tc 0.2〜2.0 s（0.1 刻み）× 報告の仕方 2 通り（v2-tc<Tc>: そろえて，v2-tc<Tc>-own: 各車の時計で）（5,510）
    stat_model    統計モデル 16 条件（3 つの通信とも同じ値）（2,320）
    stat_iso      1 つの通信だけを乱す 43 条件（ほかの通信は遅延 0.1 s）（6,235）
    stat_ttl      車車間の TTL 1.0 s で，stat_iso の車車間の 11 条件（1,595）
    stat_* の格子: 4 場面 × Q1500〜4000 × f0.4 ＋ 封鎖付き straight × Q1500〜3500 × f0.0，seed 1〜5（1 条件 145 本）

条件はどれも，評価に使う版のコード（run_sweep・run_tsk128_noyield・run_tsk165_obstacle の定数）から作る。
封鎖付き straight の封鎖の位置も run_sweep.STRAIGHT_OBSTACLE から取り，リストの行に ``OBSTACLE=...`` として書く。

使い方（リポジトリ直下から）::

    # 実行リスト（ideal_<スイート>.txt，全部を seed 1 から順に並べた ideal_all.txt，ideal_margin*.txt，ns3_*.txt，stat_*.txt）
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
EXPECTED = {
    "env5": 385,
    "env5-noyield": 385,
    "obstacle7": 1260,
    "realjct": 540,
    "margin": 5780,
    "env5-clc": 770,
    "realjct-clc": 540,
}
# 車の動きの式を CLC に合わせた版の 2 方式（TSK-175）。方式名 → --set
CLC_METHODS = {
    "v2-clc": "CLC_MOTION=1",
    "v2-clc-noyield-pos": "CLC_MOTION=1,COOP_YIELD=0,POSITION_ORDER=1",
}
CLC_SUITES = ["env5-clc", "realjct-clc"]
# 要求の開始位置を変えた評価（TSK-191。12/15 本人）。既定の 500 m は本番の run を使う
MARGINS = [200, 300, 400, 600]
DEFAULT_MARGIN = 500  # TraCI/v2/constants.py の ACTIVATION_MARGIN
MARGIN_FIRST_SEEDS = [1, 2, 3]  # 先に回す seed。残り（4・5）は時間が取れたら
MARGIN_EXPECTED = {"ideal_margin": 3468, "ideal_margin-s45": 2312}
COMM_EXPECTED = {
    "ns3_proposed": 385,
    "ns3_noyield": 385,
    "ns3_main": 770,
    "ns3_cam": 30,
    "ns3_realjct": 3,
    "stat_tc": 5510,
    "stat_model": 2320,
    "stat_iso": 6235,
    "stat_ttl": 1595,
}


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

    @staticmethod
    def margin() -> list[noyield.SetJob]:
        jobs: list[noyield.SetJob] = []
        base = [j for j in rs.build_jobs("proposed", quick=False) if j.env in ("diverge", "straight")]
        for m in MARGINS:
            for method, set_spec in obstacle.METHODS.items():
                spec = f"{set_spec},ACTIVATION_MARGIN={m}" if set_spec else f"ACTIVATION_MARGIN={m}"
                tag = f"{method}-am{m}"
                cells = [j for j in Suites.obstacle7() if j.method == method]
                cells += [j for j in base if j.env == "straight" or m < DEFAULT_MARGIN]
                jobs += [
                    noyield.SetJob(
                        method=tag,
                        scenario=j.scenario,
                        env=j.env,
                        q=j.q,
                        f=j.f,
                        seed=j.seed,
                        obstacle=j.obstacle,
                        set_spec=spec,
                    )
                    for j in cells
                ]
        return jobs

    @staticmethod
    def clc(grid: list[noyield.SetJob]) -> list[noyield.SetJob]:
        """格子 ``grid``（提案の 1 方式分）を CLC の 2 方式に写す（方式名と --set だけを替える）。"""
        return [
            noyield.SetJob(
                method=method,
                scenario=j.scenario,
                env=j.env,
                q=j.q,
                f=j.f,
                seed=j.seed,
                obstacle=j.obstacle,
                set_spec=set_spec,
            )
            for method, set_spec in CLC_METHODS.items()
            for j in grid
        ]

    @staticmethod
    def env5_clc() -> list[noyield.SetJob]:
        return Suites.clc(Suites.env5())

    @staticmethod
    def realjct_clc() -> list[noyield.SetJob]:
        return Suites.clc([j for j in Suites.realjct() if j.method == "v2"])

    BUILDERS: ClassVar[dict[str, Callable[[], list[noyield.SetJob]]]] = {
        "env5": env5,
        "env5-noyield": env5_noyield,
        "obstacle7": obstacle7,
        "realjct": realjct,
        "margin": margin,
        "env5-clc": env5_clc,
        "realjct-clc": realjct_clc,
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


class CommLists:
    """通信の評価（ns-3・統計モデル・Tc）の実行リスト。行は run_ns3_job.sh・run_stat_job.sh を評価の作業コピーから呼ぶ。

    待ち行列の側で EVAL_TREE・NS3_BIN・OUT_ROOT を export しておく。済んだ run は飛ばすので，やり直しは同じ行を流せばよい。
    """

    SCRIPTS = '"$EVAL_TREE"/scripts/eval'
    NOYIELD = "COOP_YIELD=0,POSITION_ORDER=1"
    DELAYS: ClassVar[list[float]] = [0.1, 0.2, 0.3, 0.5, 1.0]
    LOSSES: ClassVar[list[float]] = [0.1, 0.2, 0.3, 0.5, 0.7]
    GILBERT: ClassVar[list[tuple[float, float]]] = [(m, b) for m in (0.1, 0.3) for b in (0.5, 0.7, 0.9)]
    LINKS: ClassVar[dict[str, str]] = {"ul": "UL", "dl": "DL", "v2v": "V2V"}
    # Q3000 の 1 run の時間の比（12/11 の 17 本。TSK-144）。同じ seed の中は重い run から入れる
    ENV_COST: ClassVar[dict[str, float]] = {
        "merge": 1.0,
        "weave2": 1.2,
        "diverge": 1.07,
        "weave": 1.0,
        "straight": 1.03,
    }

    @classmethod
    def cost(cls, env: str, q: int, f: float) -> float:
        qf = (q / 3000) ** (2.0 if env == "merge" else 1.2)
        return cls.ENV_COST[env] * qf * (0.8 + 0.5 * f)

    @staticmethod
    def obstacle_env(env: str) -> str:
        return f"OBSTACLE={rs.STRAIGHT_OBSTACLE} " if env == "straight" else ""

    @staticmethod
    def straight_qs() -> list[int]:
        return [q for q in rs.Q_FULL if q <= 3500]

    @classmethod
    def main_grid(cls) -> list[tuple[str, int, float, int]]:
        """理想通信の env5 と同じ格子。seed 1 から順に（途中で止めても seed 1〜3 がそろう），同じ seed の中は重い順。"""
        jobs: list[tuple[str, int, float, int]] = []
        for seed in rs.SEEDS_FULL:
            batch = [(e, q, f, seed) for e in rs.MLC_ENVS for q in rs.Q_FULL for f in rs.F_FULL]
            batch += [("straight", q, 0.0, seed) for q in cls.straight_qs()]
            batch.sort(key=lambda j: -cls.cost(j[0], j[1], j[2]))
            jobs += batch
        return jobs

    @classmethod
    def limit_grid(cls) -> list[tuple[str, int, float, int]]:
        cells = [(e, q, 0.4) for e in rs.MLC_ENVS for q in rs.Q_FULL] + [
            ("straight", q, 0.0) for q in cls.straight_qs()
        ]
        return [(e, q, f, s) for s in rs.SEEDS_FULL for e, q, f in cells]

    @staticmethod
    def kv(d: dict[str, float]) -> str:
        return ",".join(f"{k}={v}" for k, v in d.items()) or "-"

    @classmethod
    def all3(cls, delay: float = 0.0, loss: float = 0.0, burst: float = 0.0) -> dict[str, float]:
        d: dict[str, float] = {}
        for p in cls.LINKS.values():
            if delay:
                d[f"{p}_DELAY"] = delay
            if loss:
                d[f"{p}_LOSS"] = loss
            if burst:
                d[f"{p}_LOSS_BURST"] = burst
        return d

    @classmethod
    def tc_conditions(cls) -> list[tuple[str, dict[str, float]]]:
        out: list[tuple[str, dict[str, float]]] = []
        for i in range(2, 21):
            t = round(i * 0.1, 1)
            out += [(f"v2-tc{t}", {"TC": t}), (f"v2-tc{t}-own", {"TC": t, "REPORT_OWN_CLOCK": 1})]
        return out

    @classmethod
    def stat_conditions(cls) -> list[tuple[str, dict[str, float]]]:
        out = [(f"v2-s-d{d}", cls.all3(delay=d)) for d in cls.DELAYS]
        out += [(f"v2-s-l{loss}", cls.all3(delay=0.1, loss=loss)) for loss in cls.LOSSES]
        out += [(f"v2-s-g{m}-b{b}", cls.all3(delay=0.1, loss=m, burst=b)) for m, b in cls.GILBERT]
        return out

    @classmethod
    def iso_conditions(cls) -> list[tuple[str, dict[str, float]]]:
        out: list[tuple[str, dict[str, float]]] = []
        for d in cls.DELAYS:
            out.append((f"v2-ic-d{d}", {"UL_DELAY": d, "DL_DELAY": d}))  # 上り＋下り（路側機との往復）
            out.append((f"v2-iv2v-d{d}", {"V2V_DELAY": d}))
        loss_conds = [(f"l{loss}", loss, 0.0) for loss in cls.LOSSES] + [(f"g{m}-b{b}", m, b) for m, b in cls.GILBERT]
        for lab, loss, burst in loss_conds:
            for g, p in cls.LINKS.items():
                s = cls.all3(delay=0.1)
                s[f"{p}_LOSS"] = loss
                if burst:
                    s[f"{p}_LOSS_BURST"] = burst
                out.append((f"v2-i{g}-{lab}", s))
        return out

    @classmethod
    def ttl_conditions(cls) -> list[tuple[str, dict[str, float]]]:
        """車車間の TTL を 1.0 s にして，車車間だけを乱す条件（基準の 0.5 s は stat_iso）。"""
        out: list[tuple[str, dict[str, float]]] = [
            (f"v2-iv2v-d{d}-ttl1.0", {"V2V_DELAY": d, "V2V_TTL": 1.0}) for d in cls.DELAYS
        ]
        for m, b in cls.GILBERT:
            s = cls.all3(delay=0.1)
            s["V2V_LOSS"] = m
            s["V2V_LOSS_BURST"] = b
            s["V2V_TTL"] = 1.0
            out.append((f"v2-iv2v-g{m}-b{b}-ttl1.0", s))
        return out

    @classmethod
    def ns3_line(cls, env: str, q: int, f: float, seed: int, out: str, tag: str, extra: str = "") -> str:
        return (
            f"OUT=$OUT_ROOT/{out} TAG={tag} {extra}{cls.obstacle_env(env)}"
            f"{cls.SCRIPTS}/run_ns3_job.sh {env} {q} {f} {seed}"
        )

    @classmethod
    def stat_line(cls, tag: str, env: str, q: int, f: float, seed: int, cond: dict[str, float]) -> str:
        return (
            f"OUT=$OUT_ROOT/stat {cls.obstacle_env(env)}"
            f"{cls.SCRIPTS}/run_stat_job.sh {tag} {env} {q} {f} {seed} {cls.kv(cond)}"
        )

    @classmethod
    def build(cls) -> dict[str, list[str]]:
        grid = cls.main_grid()
        proposed = [cls.ns3_line(e, q, f, s, "ns3", "v2-ns3") for e, q, f, s in grid]
        noyield_lines = [
            cls.ns3_line(e, q, f, s, "ns3", "v2-noyield-pos-ns3", f"SET={cls.NOYIELD} ") for e, q, f, s in grid
        ]
        # ns3_main: 同じ seed・同じ条件の提案と協調減速なしを並べる（grid は seed 順・重い順なので，交互に入れればよい）
        main = [line for pair in zip(proposed, noyield_lines, strict=True) for line in pair]
        envs5 = [*rs.MLC_ENVS, "straight"]
        cam = [(e, q, s) for s in (1, 2, 3) for e in envs5 for q in (3000, 3500 if e == "straight" else 4000)]
        cam.sort(
            key=lambda c: (not (c[0] == "merge" and c[1] == 4000), -c[1], c[2])
        )  # 合流 Q4000（1 本約 16 時間）を先頭に
        lists = {
            "ns3_proposed": proposed,
            "ns3_noyield": noyield_lines,
            "ns3_main": main,
            "ns3_cam": [
                cls.ns3_line(
                    e,
                    q,
                    0.0 if e == "straight" else 0.4,
                    s,
                    "cam",
                    "v2-ns3cam",
                    'NS3_EXTRA="--ns3-arg camHz=10" RUN_TIMEOUT=172800 ',
                )
                for e, q, s in cam
            ],
            "ns3_realjct": [
                cls.ns3_line(e, 4500, 0.4, 1, "realjct", "v2-ns3", "POOL_SIZE=400 ") for e in REALJCT_ENVS
            ],
        }
        for name, conds in (
            ("stat_tc", cls.tc_conditions()),
            ("stat_model", cls.stat_conditions()),
            ("stat_iso", cls.iso_conditions()),
            ("stat_ttl", cls.ttl_conditions()),
        ):
            # seed 1 から順に。seed の中は場面・流量・条件の順
            lists[name] = [cls.stat_line(tag, e, q, f, s, st) for e, q, f, s in cls.limit_grid() for tag, st in conds]
        return lists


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
    margin = Suites.build("margin")
    if len(margin) != EXPECTED["margin"] and not allow_partial:
        raise SystemExit(f"margin の本数が想定と違います（期待: {EXPECTED['margin']}，受け取り: {len(margin)}）")
    for name, keep in (
        ("ideal_margin", lambda seed: seed in MARGIN_FIRST_SEEDS),
        ("ideal_margin-s45", lambda seed: seed not in MARGIN_FIRST_SEEDS),
    ):
        picked = sorted(
            (
                (j.seed, MARGINS.index(int(j.method.rsplit("-am", 1)[1])), -j.q, -j.f, j.name),
                'cd "$EVAL_TREE" && .venv/bin/python scripts/eval/tsk181_jobs.py run '
                f'--suite margin --name {shlex.quote(j.name)} --out "$OUT_ROOT/ideal/margin"',
            )
            for j in margin
            if keep(j.seed)
        )
        if len(picked) != MARGIN_EXPECTED[name] and not allow_partial:
            raise SystemExit(
                f"{name} の本数が想定と違います（期待: {MARGIN_EXPECTED[name]}，受け取り: {len(picked)}）"
            )
        (out / f"{name}.txt").write_text("".join(line + "\n" for _, line in picked))
        print(f"{name}: {len(picked)} 本 → {out / f'{name}.txt'}")
    for suite in CLC_SUITES:
        jobs = Suites.build(suite)
        if len(jobs) != EXPECTED[suite] and not allow_partial:
            raise SystemExit(f"{suite} の本数が想定と違います（期待: {EXPECTED[suite]}，受け取り: {len(jobs)}）")
        clc_lines = sorted(
            (
                (j.seed, -j.q, -j.f, j.name),
                'cd "$EVAL_TREE" && .venv/bin/python scripts/eval/tsk181_jobs.py run '
                f'--suite {suite} --name {shlex.quote(j.name)} --out "$OUT_ROOT/ideal/{suite}"',
            )
            for j in jobs
        )
        (out / f"ideal_{suite}.txt").write_text("".join(line + "\n" for _, line in clc_lines))
        print(f"{suite}: {len(clc_lines)} 本 → {out / f'ideal_{suite}.txt'}")
    for name, lines in CommLists.build().items():
        if len(lines) != COMM_EXPECTED[name] and not allow_partial:
            raise SystemExit(
                f"{name} の本数が想定と違います（期待: {COMM_EXPECTED[name]}，受け取り: {len(lines)}）。"
                "EVAL_SEEDS などで絞っているなら --allow-partial を付ける"
            )
        (out / f"{name}.txt").write_text("".join(line + "\n" for line in lines))
        print(f"{name}: {len(lines)} 本 → {out / f'{name}.txt'}")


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
