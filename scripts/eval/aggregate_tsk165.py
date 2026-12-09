#!/usr/bin/env python3
"""TSK-165: 封鎖を重ねた 7 条件の run（run_tsk165_obstacle.py の出力）を、条件 × 方式でまとめる。

run ごとに本体の CSV（末尾 1 行）、``__obstacle_summary.csv``、``__obstacle_passages.csv``、ログを読み、次を数える::

    mlc / avoid        行き先への車線変更・封鎖の回避の要求数と、締切内の完了数
    collisions         衝突
    canceled           流入締切（simulation_time）の時点で挿入待ちのまま入れなかった車
    passages_close     封鎖の出現から流入締切までに封鎖を越えた（範囲外へ退出した）台数
    throughput_post    封鎖のあとの流量 [台/h]（窓は最後の車が抜けた時刻まで。入れなかった車が多い run ほど高く出る）
    max_queue_m        封鎖車線の上流の最大待ち行列長 [m]
    reversals / occupied / pass_through   3 s 以内に元の車線へ戻った回数・車体が重なる車線変更・すり抜け
    lane_end           SUMO が車線の端で止めた車（台数）

``passages_close`` は流入締切までの台数なので、入れなかった車の数（``canceled``）と並べて読む。
``throughput_post`` だけでは、入れなかった車が多い方式ほど窓が短くなって高く出る。

出力（``--out``、既定 ``scripts/eval/out/tsk165/summary/``）::

    runs.csv           run ごとの値
    by_q.csv           条件 × 方式 × Q（f・seed 通算）
    by_condition.csv   条件 × 方式（全グリッド通算）
    by_condition.md    by_condition.csv の表

使い方（リポジトリ直下から）::

    uv run python scripts/eval/aggregate_tsk165.py
    uv run python scripts/eval/aggregate_tsk165.py --raw <raw/> --out <出力先>
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
from pathlib import Path
import re
import sys

import pandas as pd

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from run_tsk165_obstacle import CONDITIONS, METHODS, OUT_DIR  # noqa: E402

PASSAGE_BIN_S = 30.0  # v2/obstacle_metrics.py の PASSAGE_BIN_S と同じ
CONDITION_LABELS = {c.scenario: (c.cid, "①②③④⑤⑥⑦"[i]) for i, c in enumerate(CONDITIONS)}
METHOD_LABELS = {"v2": "提案", "v2-noyield-pos": "協調減速なし"}
NAME_RE = re.compile(
    r"^(?P<method>v2(?:-[a-z0-9-]+)?)__(?P<scenario>[A-Za-z0-9_]+?)__Q(?P<q>\d+)__f(?P<f>[0-9.]+)__s(?P<seed>\d+)"
    r"__obs[0-9-]+\.csv$"
)
FEASIBILITY_RE = re.compile(
    r"lane changes into an occupied position: (\d+); pass-through lane changes: (\d+); "
    r"lane changes back within [0-9.]+ s: (\d+)"
)
LANE_END_RE = re.compile(r"Vehicle '([^']+)' performs emergency stop at the end of lane")
SUM_COLS = [
    "mlc_total",
    "mlc_completed",
    "avoid_total",
    "avoid_completed",
    "collisions",
    "canceled",
    "passages_close",
    "reversals",
    "occupied",
    "pass_through",
    "lane_end",
]
MEAN_COLS = ["throughput_post", "max_queue_m", "avg_speed", "avg_travel_time"]


@dataclass(frozen=True)
class Tsk165Run:
    """封鎖を重ねた 1 run の集計値。"""

    cid: str
    label: str
    scenario: str
    method: str
    q: int
    f: float
    seed: int
    mlc_total: int
    mlc_completed: int
    avoid_total: int
    avoid_completed: int
    collisions: int
    canceled: int
    passages_close: int
    throughput_post: float
    max_queue_m: float
    avg_speed: float
    avg_travel_time: float
    reversals: int
    occupied: int
    pass_through: int
    lane_end: int

    @classmethod
    def load(cls, main_csv: Path, log_dir: Path) -> Tsk165Run:
        """本体の CSV と、同じ名前の sidecar・ログから 1 run を読む。"""
        m = NAME_RE.match(main_csv.name)
        if m is None:
            raise ValueError(
                f"run 名の形が想定と違います（期待: <方式>__<条件>__Q..__f..__s..__obs...csv、受け取り: {main_csv.name}）"
            )
        scenario = m["scenario"]
        if scenario not in CONDITION_LABELS:
            raise ValueError(f"未知の条件です（期待: {sorted(CONDITION_LABELS)}、受け取り: {scenario}）")
        cid, label = CONDITION_LABELS[scenario]
        stem = main_csv.with_suffix("")
        main = cls._last_row(main_csv)
        summary = cls._last_row(Path(f"{stem}__obstacle_summary.csv"))
        close = float(main["simulation_time"])
        occupied, pass_through, reversals, lane_end = cls._log_counts(log_dir / f"{stem.name}.log")
        return cls(
            cid=cid,
            label=label,
            scenario=scenario,
            method=m["method"],
            q=int(m["q"]),
            f=float(m["f"]),
            seed=int(m["seed"]),
            mlc_total=int(main["mandatory_lc_total"]),
            mlc_completed=int(main["mandatory_lc_completed"]),
            avoid_total=int(main["avoidance_lc_total"]),
            avoid_completed=int(main["avoidance_lc_completed"]),
            collisions=int(main["total_collisions"]),
            canceled=int(main["canceled_vehicles"]),
            passages_close=cls._passages_until(
                Path(f"{stem}__obstacle_passages.csv"), float(summary["window_start_s"]), close
            ),
            throughput_post=float(summary["throughput_post_vph"]),
            max_queue_m=float(summary["max_queue_m"]),
            avg_speed=float(main["average_speed"]),
            avg_travel_time=float(main["average_travel_time"]),
            reversals=reversals,
            occupied=occupied,
            pass_through=pass_through,
            lane_end=lane_end,
        )

    @staticmethod
    def _last_row(path: Path) -> dict[str, str]:
        with open(path, newline="") as fh:
            rows = list(csv.DictReader(fh))
        if not rows:
            raise ValueError(f"行がありません（期待: 1 行以上、受け取り: 0 行。{path}）")
        return rows[-1]

    @staticmethod
    def _passages_until(path: Path, window_start: float, close: float) -> int:
        """封鎖の出現から流入締切までに封鎖を越えた台数（30 s のビンの境界が流入締切に一致することを確かめる）。"""
        bins = (close - window_start) / PASSAGE_BIN_S
        if abs(bins - round(bins)) > 1e-9:
            raise ValueError(
                f"流入締切がビンの境界にありません（期待: 出現から {PASSAGE_BIN_S:g} s の倍数、"
                f"受け取り: 出現 {window_start:g} s・締切 {close:g} s。{path.name}）"
            )
        if not path.exists():
            return 0  # 窓の中で 1 台も抜けなかった run は passages の行が無い
        with open(path, newline="") as fh:
            return sum(int(r["arrivals"]) for r in csv.DictReader(fh) if float(r["bin_start_s"]) < close)

    @staticmethod
    def _log_counts(path: Path) -> tuple[int, int, int, int]:
        """ログから現実性の検査の 3 つと、SUMO が車線の端で止めた車の台数を読む。"""
        text = path.read_text(errors="ignore")
        m = FEASIBILITY_RE.search(text)
        if m is None:
            raise ValueError(f"ログに現実性の検査の行がありません（期待: 'lane changes back within ...'。{path}）")
        return int(m[1]), int(m[2]), int(m[3]), len(set(LANE_END_RE.findall(text)))


class Tsk165Summary:
    """run の表から、条件 × 方式（× Q）の表を作る。"""

    @staticmethod
    def collect(raw_dir: Path, log_dir: Path) -> pd.DataFrame:
        files = sorted(p for p in raw_dir.glob("*__obs*.csv") if NAME_RE.match(p.name))
        if not files:
            raise ValueError(f"run が見つかりません（期待: {raw_dir} に <方式>__<条件>__...__obs...csv）")
        df = pd.DataFrame([asdict(Tsk165Run.load(p, log_dir)) for p in files])
        unknown = sorted(set(df["method"]) - set(METHODS))
        if unknown:
            raise ValueError(f"未知の方式です（期待: {list(METHODS)}、受け取り: {unknown}）")
        return df.sort_values(["cid", "method", "q", "f", "seed"]).reset_index(drop=True)

    @staticmethod
    def summarize(runs: pd.DataFrame, by: list[str]) -> pd.DataFrame:
        g = runs.groupby(by, sort=True)
        out = g[SUM_COLS].sum()
        out.insert(0, "runs", g.size())
        for col in MEAN_COLS:
            out[f"{col}_mean"] = g[col].mean().round(2)
        out["max_queue_m_max"] = g["max_queue_m"].max()
        out["mlc_rate"] = (out["mlc_completed"] / out["mlc_total"]).round(4)
        out["avoid_rate"] = (out["avoid_completed"] / out["avoid_total"]).round(4)
        return out.reset_index()

    @staticmethod
    def markdown(table: pd.DataFrame) -> str:
        cols = [
            ("条件", lambda r: f"{r['label']} {r['scenario']}"),
            ("方式", lambda r: METHOD_LABELS.get(r["method"], r["method"])),
            ("run", lambda r: f"{r['runs']}"),
            ("締切達成", lambda r: f"{r['mlc_completed']}/{r['mlc_total']}"),
            ("回避", lambda r: f"{r['avoid_completed']}/{r['avoid_total']}"),
            ("衝突", lambda r: f"{r['collisions']}"),
            ("入れなかった車", lambda r: f"{r['canceled']}"),
            ("締切までに越えた台数", lambda r: f"{r['passages_close']}"),
            ("封鎖のあとの流量（平均）", lambda r: f"{r['throughput_post_mean']:.0f}"),
            ("最大待ち行列（平均・最大）", lambda r: f"{r['max_queue_m_mean']:.0f}・{r['max_queue_m_max']:.0f}"),
            ("平均旅行時間", lambda r: f"{r['avg_travel_time_mean']:.1f}"),
            ("往復・重なり・すり抜け", lambda r: f"{r['reversals']}・{r['occupied']}・{r['pass_through']}"),
            ("端の停止", lambda r: f"{r['lane_end']}"),
        ]
        lines = ["| " + " | ".join(c for c, _ in cols) + " |", "|" + "---|" * len(cols)]
        for _, row in table.iterrows():
            lines.append("| " + " | ".join(fn(row) for _, fn in cols) + " |")
        return "\n".join(lines) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--raw", type=Path, default=OUT_DIR / "raw")
    ap.add_argument("--logs", type=Path, help="ログの場所（既定: --raw と同じ階層の logs/）")
    ap.add_argument("--out", type=Path, default=OUT_DIR / "summary")
    args = ap.parse_args()
    log_dir = args.logs or args.raw.parent / "logs"

    runs = Tsk165Summary.collect(args.raw, log_dir)
    args.out.mkdir(parents=True, exist_ok=True)
    runs.to_csv(args.out / "runs.csv", index=False)
    Tsk165Summary.summarize(runs, ["cid", "label", "scenario", "method", "q"]).to_csv(
        args.out / "by_q.csv", index=False
    )
    by_cond = Tsk165Summary.summarize(runs, ["cid", "label", "scenario", "method"])
    by_cond.to_csv(args.out / "by_condition.csv", index=False)
    (args.out / "by_condition.md").write_text(Tsk165Summary.markdown(by_cond))
    print(f"runs={len(runs)} → {args.out}")
    print(Tsk165Summary.markdown(by_cond))


if __name__ == "__main__":
    main()
