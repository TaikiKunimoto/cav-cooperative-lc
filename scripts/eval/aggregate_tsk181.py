#!/usr/bin/env python3
"""TSK-181: 本番の評価の run（理想通信・統計モデル・ns-3）を 1 run 1 行の表にまとめ，条件ごとの表と図を作る。

入力は ``--runs 名前=フォルダ``（何度でも）。フォルダの下を探して，run の本体の CSV
（``<方式>__<場面>__Q<q>__f<f>__s<seed>[__obs<車線>-<位置>-<時刻>].csv``）を拾い，同じ名前の sidecar・ログ・記録を読む。
置き方は 3 通りとも読める::

    tsk181_jobs.py の出力      raw/<名前>.csv，logs/<名前>.log，runs/<名前>.json
    run_stat_job.sh の出力     <名前>.csv，<名前>.log，<名前>__meta.txt
    run_ns3_job.sh の出力      <名前>.csv，<名前>__v2.log，<名前>__meta.txt，<名前>__ns3_prr.csv など

run ごとの列（runs.csv）::

    label・method・base・scenario・sym・q・f・seed   名前と場面。base は提案（v2）か協調減速なし（v2-noyield-pos）。
                                                    sym は E1〜E5・C1〜C7（それ以外は場面の名前）
    comm・tc・own_clock・set                       通信（ideal・stat・ns3），Tc，各車の時計で報告したか，--set の中身
    mlc_* ・ avoid_*                                必須の車線変更と回避の要求数・締切内の完了数
    mlc_rate・avoid_rate・combined_rate            必須の車線変更だけ・回避だけ・両方を合わせた達成率（3 つとも出す）
    collisions・canceled・avg_speed・avg_travel_time・exit_throughput   安全と流れ（exit_throughput は aggregate.py と同じ定義）
    throughput_post・max_queue_m                   封鎖のある run だけ（__obstacle_summary.csv）
    avoid_requests・avoid_uncounted・avoid_stuck_end
                                                    封鎖のある run だけ。sidecar の回避の要求数，そのうち本体 CSV の
                                                    avoid_total に入っていない数，終わりに封鎖の車線に残った車の数
    occupied・pass_through・reversals・lane_end・stranded・teleports・tie_rounds・double_assign
                                                    ログにある現実性の検査と調停の検査（どれも 0 のはず）
    min_gap・min_gap_veh・min_gap_steps・min_gap_deepest
                                                    前の車との車間が最小車間距離を割った回数（0 のはず）・車の数・
                                                    車と step の数・最も深く割った値 [m]（衝突は車体が重なったときだけ
                                                    数える版から。行が無い古い版の run は空）
    ebrake                                          急ブレーキの数（0 とは限らないので参考）
    lc_next_step・lc_next_step_veh・lc_onward・lc_onward_veh
                                                    車線を移った次の step にまた移った数と車の数，3 s 以内に元の
                                                    車線ではない車線へさらに移った数と車の数（参考。ログに行が
                                                    無い古い版の run は空）
    stop_max・stop_over20                          要求が 1 m/s 未満だった時間の最長と，20 s を超えた要求の数
    ul_*・dl_*・v2v_*・rsu_report_coverage など    __comm.csv の列（通信を入れた run と V2_COMM_LOG=1 の run）
    ns3_prr_*・ns3_lat_p*_*・ns3_occ_*             ns-3 の届いた割合・遅延の分位点 [ms]・使われた資源の割合
    git・dirty・duration_s                          版の sha，未コミットのまま回したか，1 run の秒

出力（``--out``）::

    runs.csv          run ごと
    by_q.csv          label・base・method・場面・Q ごと（f・seed 通算。率は要求数を足してから割る）
    by_scenario.csv   label・base・method・場面ごと（全グリッド通算）と by_scenario.md
    comm.csv          通信の指標の平均（通信を入れた run）
    margin.csv        要求の開始位置（ACTIVATION_MARGIN）ごとの達成率と平均旅行時間（TSK-191。500 m は本番の run を同じ seed で）
    local_loss.csv・local_loss_by_q.csv・local_loss.md
                      局所的なロスの指標（リンクごと。下の LocalLoss）。場面ごと・Q ごと・方式ごと（場面と Q を通算）
    ns3_prr_by_dist.csv   ns-3 の種類・距離 50 m ごとの届いた割合
    checks.md         run の数，版，検査の数が 0 でない run，ログが見つからない run
    figures/*.png     達成率と平均旅行時間の Q ごとの図，Tc の図，遅延・ロスの図，ns-3 の距離ごとの届いた割合，
                      要求の開始位置ごとの達成率と平均旅行時間の図，
                      ns-3 の局所的なロスの Q ごとの図（続けて落ちた割合・情報が無かった割合）

使い方（リポジトリ直下から）::

    uv run python scripts/eval/aggregate_tsk181.py --out <出力> \\
        --runs env5=<OUT_ROOT>/ideal/env5 --runs env5-noyield=<OUT_ROOT>/ideal/env5-noyield \\
        --runs obstacle7=<OUT_ROOT>/ideal/obstacle7 --runs realjct=<OUT_ROOT>/ideal/realjct \\
        --runs stat=<OUT_ROOT>/stat --runs ns3=<OUT_ROOT>/ns3 --runs cam=<OUT_ROOT>/cam \\
        --runs ns3-realjct=<OUT_ROOT>/realjct --runs margin=<OUT_ROOT>/ideal/margin
    # 12/11 の実在の JCT のように方式の名前が違うとき: --alias prop=v2 --alias noyield=v2-noyield-pos
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable
import csv
import json
import math
from pathlib import Path
import re
import sys
from typing import Any, ClassVar

import pandas as pd

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from aggregate import METRIC_COLS  # noqa: E402
from request_stats import STOP_OVER_S, RequestStats  # noqa: E402
from run_tsk165_obstacle import CONDITIONS  # noqa: E402

NAME_RE = re.compile(
    r"^(?P<method>[A-Za-z0-9][A-Za-z0-9.\-]*)__(?P<scenario>[A-Za-z0-9_]+?)__Q(?P<q>\d+)__f(?P<f>[0-9.]+)"
    r"__s(?P<seed>\d+)(?:__obs(?P<obs>[0-9]+-[0-9]+-[0-9]+))?\.csv$"
)
FEASIBILITY_RE = re.compile(
    r"lane changes into an occupied position: (\d+); pass-through lane changes: (\d+); "
    r"lane changes back within [0-9.]+ s: (\d+)"
)
STRANDED_RE = re.compile(r"vehicles in a lane off their route without an operation: (\d+)")
MIN_GAP_RE = re.compile(
    r"times below the minimum gap \([0-9.]+ m\): (\d+) \((\d+) vehicles, (\d+) vehicle-steps\); "
    r"deepest: (-?[0-9.]+|-) m"
)
CHAINED_RE = re.compile(
    r"lane changes again in the next step: (\d+) \((\d+) vehicles\); "
    r"onward lane changes within [0-9.]+ s: (\d+) \((\d+) vehicles\)"
)
EBRAKE_RE = re.compile(r"emergency brake events \(decel above \|MAX_DECEL\|\): (\d+)")
TIE_RE = re.compile(r"Phase A: Tc rounds with key ties \(should be 0\): (\d+)")
DOUBLE_RE = re.compile(r"Phase B: Tc rounds with double-assigned providers \(should be 0\): (\d+)")
LANE_END_RE = re.compile(r"Vehicle '([^']+)' performs emergency stop at the end of lane")
ELAPSED_RE = re.compile(r"Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (?:(\d+):)?(\d+):([0-9.]+)")

NOYIELD_SET = "COOP_YIELD=0"
BASE_LABELS = {"v2": "Proposed", "v2-noyield-pos": "No cooperative deceleration"}
BASE_SHORT = {"v2": "Proposed", "v2-noyield-pos": "No coop. decel."}
# 環境の記号。合流・分流・封鎖付き直線・片側織り込み・両側織り込みの順で、5 シナリオの図のパネルもこの順に並ぶ
ENV_SYMBOLS = {"merge": "E1", "diverge": "E2", "straight_obs": "E3", "weave": "E4", "weave2": "E5"}
COND_SYMBOLS = {c.scenario: c.cid.upper() for c in CONDITIONS}
# 0 のはずの数（checks.md に 0 でない run を並べる）。急ブレーキ（ebrake）は 0 とは限らないので参考に回す
COUNT_CHECKS = [
    "collisions",
    "occupied",
    "pass_through",
    "reversals",
    "lane_end",
    "stranded",
    "teleports",
    "tie_rounds",
    "double_assign",
    "min_gap",
]
CHAINED_COLS = ["lc_next_step", "lc_next_step_veh", "lc_onward", "lc_onward_veh"]
INFO_COUNTS = ["ebrake", "min_gap_veh", "min_gap_steps", *CHAINED_COLS]
SUM_COLS = [
    "mlc_total",
    "mlc_completed",
    "avoid_total",
    "avoid_completed",
    "avoid_requests",
    "avoid_uncounted",
    "avoid_stuck_end",
    "canceled",
    *COUNT_CHECKS,
    *INFO_COUNTS,
    "stop_over20",
]
MEAN_COLS = ["avg_speed", "avg_travel_time", "exit_throughput", "throughput_post", "max_queue_m", "duration_s"]
COMM_MEAN = [
    f"{p}_{m}"
    for p in ("ul", "dl", "v2v")
    for m in (
        "miss_rate",
        "mean_age_s",
        "link_prr",
        "ipg_ge_1s",
        "ipg_p999_s",
        "loss_in_1s_runs",
        "link_prr_min",
        "link_prr_p10",
        "mean_latency_ms",
    )
] + ["rsu_report_coverage"]
COMM_SUM = ["beliefs_stale", "beliefs_missing", "yields_no_info", "yields_stale", "dlc_unseen_requesters"]
NS3_KINDS = ("uplink", "downlink", "v2v")
LINKS = {"ul": "Uplink", "dl": "Downlink", "v2v": "V2V"}


class RunFiles:
    """1 run の本体の CSV から，sidecar・ログ・記録の場所を探す。"""

    def __init__(self, main_csv: Path) -> None:
        self.main = main_csv
        self.stem = main_csv.with_suffix("")
        self.name = self.stem.name

    def sidecar(self, suffix: str) -> Path:
        return Path(f"{self.stem}{suffix}")

    def log(self) -> Path | None:
        d = self.main.parent
        for cand in (
            d / f"{self.name}.log",
            d / f"{self.name}__v2.log",
            d / f"{self.name}.stdout",
            d.parent / "logs" / f"{self.name}.log",
        ):
            if cand.exists():
                return cand
        return None

    def record(self, manifest: Manifest | None) -> dict[str, Any]:
        """版・未コミット・--set・秒（__meta.txt，runs/<名前>.json，.time，run_sweep の manifest.json のどれかから）。"""
        out: dict[str, Any] = {"git": None, "dirty": None, "set": "", "duration_s": None}
        if manifest is not None and self.name in manifest.jobs:
            job = manifest.jobs[self.name]
            out.update(
                git=manifest.git, dirty=manifest.dirty, set=job.get("set_spec") or "", duration_s=job.get("duration_s")
            )
        meta = self.sidecar("__meta.txt")
        if meta.exists():
            for line in meta.read_text(errors="ignore").splitlines():
                key, _, value = line.partition(" ")
                if key == "git":
                    out["git"] = value.strip()[:9]
                elif key == "git_dirty_lines":
                    out["dirty"] = value.strip() not in ("", "0")
                elif key == "set":
                    out["set"] = "" if value.strip() == "-" else value.strip()
                elif key == "pool":  # ns-3: "pool 400 set <SET> extra <...>"
                    m = re.search(r"\bset (\S*)", value)
                    out["set"] = m[1] if m and m[1] != "extra" else ""
        rec = self.main.parent.parent / "runs" / f"{self.name}.json"
        if rec.exists():
            data = json.loads(rec.read_text())
            out["git"] = str(data["metadata"]["git_commit"])[:9]
            out["dirty"] = bool(data["metadata"]["git_dirty"])
            out["set"] = data.get("set_spec") or ""
            out["duration_s"] = data.get("duration_s")
        timing = self.sidecar(".time")
        if out["duration_s"] is None and timing.exists():
            m = ELAPSED_RE.search(timing.read_text(errors="ignore"))
            if m:
                out["duration_s"] = int(m[1] or 0) * 3600 + int(m[2]) * 60 + float(m[3])
        return out


class Manifest:
    """run_sweep 形式の manifest.json（フォルダの直下）。あれば，載っている run（ok・skipped）だけを数える。

    run_sweep は済んだ run を飛ばすので，同じ raw/ に別の版の run が残っていることがある（12/11 の 5 環境など）。
    """

    def __init__(self, path: Path) -> None:
        data = json.loads(path.read_text())
        meta = data.get("metadata", {})
        self.git = str(meta.get("git_commit") or "")[:9] or None
        self.dirty = bool(meta.get("git_dirty")) if "git_dirty" in meta else None
        self.jobs = {
            j["name"]: j for j in data.get("jobs", []) if j.get("status") in ("ok", "skipped") and j.get("name")
        }

    @classmethod
    def find(cls, root: Path) -> Manifest | None:
        path = root / "manifest.json"
        return cls(path) if path.exists() else None


class RunRow:
    """run の 1 行を作る。"""

    @staticmethod
    def last_row(path: Path) -> dict[str, str] | None:
        if not path.exists():
            return None
        with open(path, newline="") as fh:
            rows = list(csv.DictReader(fh))
        return rows[-1] if rows else None

    @staticmethod
    def num(v: Any) -> float | None:
        try:
            x = float(v)
        except (TypeError, ValueError):
            return None
        return None if math.isnan(x) else x

    @classmethod
    def build(
        cls, label: str, main_csv: Path, alias: dict[str, str], manifest: Manifest | None = None
    ) -> tuple[dict[str, Any] | None, str]:
        m = NAME_RE.match(main_csv.name)
        if m is None:
            return None, "名前の形が違う"
        files = RunFiles(main_csv)
        if manifest is not None and files.name not in manifest.jobs:
            return None, "manifest.json に無い（同じフォルダに残った別の版の run）"
        main = cls.last_row(main_csv)
        if main is None:
            return None, "本体の CSV が空"
        method = alias.get(m["method"], m["method"])
        rec = files.record(manifest)
        set_spec = rec["set"] or ""
        base = "v2-noyield-pos" if ("noyield" in method or NOYIELD_SET in set_spec) else "v2"
        scenario = m["scenario"]
        row: dict[str, Any] = {
            "label": label,
            "method": method,
            "base": base,
            "scenario": scenario,
            "sym": ENV_SYMBOLS.get(scenario) or COND_SYMBOLS.get(scenario) or scenario,
            "q": int(m["q"]),
            "f": float(m["f"]),
            "seed": int(m["seed"]),
            "obstacle": (m["obs"] or "").replace("-", ","),
            "set": set_spec,
            "tc": cls.set_value(set_spec, "TC"),
            "own_clock": cls.set_value(set_spec, "REPORT_OWN_CLOCK") == 1.0,
            "git": rec["git"],
            "dirty": rec["dirty"],
            "duration_s": rec["duration_s"],
        }
        for src, dst in METRIC_COLS.items():
            row[dst] = cls.num(main.get(src))
        row["mlc_rate"] = cls.ratio(row["mlc_completed"], row["mlc_total"])
        row["avoid_rate"] = cls.ratio(row["avoid_completed"], row["avoid_total"])
        row["combined_rate"] = cls.ratio(
            (row["mlc_completed"] or 0) + (row["avoid_completed"] or 0),
            (row["mlc_total"] or 0) + (row["avoid_total"] or 0),
        )
        row["exit_throughput"] = (
            row["exited"] * 3600.0 / row["sim_time"] if row["exited"] is not None and row["sim_time"] else None
        )
        obst = cls.last_row(files.sidecar("__obstacle_summary.csv")) or {}
        row["throughput_post"] = cls.num(obst.get("throughput_post_vph"))
        row["max_queue_m"] = cls.num(obst.get("max_queue_m"))
        row["avoid_requests"] = cls.num(obst.get("avoid_requests"))
        row["avoid_stuck_end"] = cls.num(obst.get("avoid_stuck_at_end"))
        row["avoid_uncounted"] = (
            row["avoid_requests"] - (row["avoid_total"] or 0) if row["avoid_requests"] is not None else None
        )
        row.update(cls.log_counts(files.log()))
        req_path = files.sidecar("__requests.csv")
        stopped = RequestStats.read(req_path)["stopped_time"] if req_path.exists() else pd.Series(dtype=float)
        row["stop_max"] = float(stopped.max()) if stopped.notna().any() else None
        row["stop_over20"] = int((stopped > STOP_OVER_S).sum()) if stopped.notna().any() else None
        comm = cls.last_row(files.sidecar("__comm.csv"))
        row["comm"] = "ns3" if (comm or {}).get("comm_model") == "ns3" else ("stat" if comm else "ideal")
        for k, v in (comm or {}).items():
            if k != "comm_model" and not k.startswith("rule_"):
                row[k] = cls.num(v)
        row.update(cls.ns3_summary(files))
        return row, ""

    @staticmethod
    def ratio(num: float | None, den: float | None) -> float | None:
        return num / den if num is not None and den else None

    @staticmethod
    def set_value(set_spec: str, key: str) -> float | None:
        for item in set_spec.split(","):
            k, _, v = item.partition("=")
            if k.strip() == key:
                try:
                    return float(v)
                except ValueError:
                    return None
        return None

    @staticmethod
    def log_counts(path: Path | None) -> dict[str, Any]:
        keys = [
            "occupied",
            "pass_through",
            "reversals",
            "lane_end",
            "stranded",
            "ebrake",
            "teleports",
            "tie_rounds",
            "double_assign",
            *CHAINED_COLS,
            "min_gap",
            "min_gap_veh",
            "min_gap_steps",
            "min_gap_deepest",
        ]
        out: dict[str, Any] = dict.fromkeys(keys)
        out["log_found"] = path is not None
        if path is None:
            return out
        text = path.read_text(errors="ignore")
        if (fm := FEASIBILITY_RE.search(text)) is not None:
            out["occupied"], out["pass_through"], out["reversals"] = int(fm[1]), int(fm[2]), int(fm[3])
        if (gm := MIN_GAP_RE.search(text)) is not None:
            out["min_gap"], out["min_gap_veh"], out["min_gap_steps"] = int(gm[1]), int(gm[2]), int(gm[3])
            out["min_gap_deepest"] = None if gm[4] == "-" else float(gm[4])
        if (cm := CHAINED_RE.search(text)) is not None:
            for i, col in enumerate(CHAINED_COLS, start=1):
                out[col] = int(cm[i])
        for key, rx in (
            ("stranded", STRANDED_RE),
            ("ebrake", EBRAKE_RE),
            ("tie_rounds", TIE_RE),
            ("double_assign", DOUBLE_RE),
        ):
            if (mm := rx.search(text)) is not None:
                out[key] = int(mm[1])
        out["lane_end"] = len(set(LANE_END_RE.findall(text)))
        out["teleports"] = text.count("Teleporting vehicle")
        return out

    @staticmethod
    def ns3_summary(files: RunFiles) -> dict[str, Any]:
        out: dict[str, Any] = {}
        prr = files.sidecar("__ns3_prr.csv")
        if prr.exists():
            df = pd.read_csv(prr)
            for kind in NS3_KINDS:
                d = df[df["kind"] == kind]
                out[f"ns3_prr_{kind}"] = d["received"].sum() / d["sent"].sum() if d["sent"].sum() else None
        lat = files.sidecar("__ns3_latency.csv")
        if lat.exists():
            df = pd.read_csv(lat)
            for kind in NS3_KINDS:
                hist = df[df["kind"] == kind].groupby("latency_ms")["count"].sum().sort_index()
                for q in (50, 90, 99):
                    out[f"ns3_lat_p{q}_{kind}"] = Hist.quantile(hist, q / 100)
        occ = files.sidecar("__ns3_occupancy.csv")
        if occ.exists():
            df = pd.read_csv(occ)
            share = df["used"] / df["resources"]
            out["ns3_occ_mean"] = float(share.mean()) if len(share) else None
            out["ns3_occ_p99"] = float(share.quantile(0.99)) if len(share) else None
        return out


class Hist:
    @staticmethod
    def quantile(hist: pd.Series, q: float) -> float | None:
        """度数分布（添字が値，値が度数）の q 分位点（小さい方から ceil(q × 総数) 番目）。"""
        total = int(hist.sum())
        if total == 0:
            return None
        rank = math.ceil(q * total)
        return float(hist.index[(hist.cumsum() >= rank).to_numpy().argmax()])


class Collect:
    """フォルダから run を集める。"""

    @staticmethod
    def main_csvs(root: Path) -> Iterable[Path]:
        for p in sorted(root.rglob("*.csv")):
            if NAME_RE.match(p.name):
                yield p

    @classmethod
    def runs(
        cls, roots: list[tuple[str, Path]], alias: dict[str, str]
    ) -> tuple[pd.DataFrame, pd.DataFrame, list[str]]:
        rows: list[dict[str, Any]] = []
        req_frames: list[pd.DataFrame] = []
        skipped: list[str] = []
        for label, root in roots:
            if not root.is_dir():
                raise SystemExit(f"--runs のフォルダがありません（受け取り: {label}={root}）")
            n = 0
            manifest = Manifest.find(root)
            for p in cls.main_csvs(root):
                row, why = RunRow.build(label, p, alias, manifest)
                if row is None:
                    skipped.append(f"{p}（{why}）")
                    continue
                rows.append(row)
                n += 1
                req = RunFiles(p).sidecar("__requests.csv")
                if req.exists():
                    req_frames.append(
                        RequestStats.read(req).assign(
                            label=label, base=row["base"], method=row["method"], scenario=row["scenario"], q=row["q"]
                        )
                    )
            print(f"[aggregate_tsk181] {label}: {n} run（{root}）", flush=True)
        if not rows:
            raise SystemExit("run が 1 本も見つかりません")
        df = pd.DataFrame(rows).sort_values(["label", "base", "method", "scenario", "q", "f", "seed"])
        reqs = pd.concat(req_frames, ignore_index=True) if req_frames else pd.DataFrame()
        return df.reset_index(drop=True), reqs, skipped


class Tables:
    """条件ごとの表。率は要求数を足してから割る（run ごとの率の平均ではない）。"""

    @staticmethod
    def group(runs: pd.DataFrame, reqs: pd.DataFrame, by: list[str]) -> pd.DataFrame:
        g = runs.groupby(by, sort=True, dropna=False)
        out = g[[c for c in SUM_COLS if c in runs]].sum(min_count=1)
        out.insert(0, "runs", g.size())
        for col in MEAN_COLS:
            if col in runs and runs[col].notna().any():
                out[f"{col}_mean"] = g[col].mean().round(3)
        out["stop_max"] = g["stop_max"].max()
        out["mlc_rate"] = (out["mlc_completed"] / out["mlc_total"]).round(4)
        out["avoid_rate"] = (out["avoid_completed"] / out["avoid_total"]).round(4)
        out["combined_rate"] = (
            (out["mlc_completed"] + out["avoid_completed"].fillna(0))
            / (out["mlc_total"] + out["avoid_total"].fillna(0))
        ).round(4)
        if not reqs.empty and all(c in reqs for c in by):
            t = RequestStats.summarize(reqs, by)[["t_p50", "t_p90"]].round(2)
            out = out.join(t, how="left")
        return out.reset_index()

    @staticmethod
    def comm(runs: pd.DataFrame, by: list[str]) -> pd.DataFrame | None:
        sub = runs[runs["comm"] != "ideal"]
        if sub.empty:
            return None
        cols_mean = [c for c in COMM_MEAN + [c for c in runs if c.startswith("ns3_")] if c in sub]
        cols_sum = [c for c in COMM_SUM if c in sub]
        g = sub.groupby(by, sort=True, dropna=False)
        out = g[cols_mean].mean().round(4).join(g[cols_sum].sum(min_count=1))
        out.insert(0, "runs", g.size())
        return out.reset_index()

    @staticmethod
    def ns3_prr_by_dist(roots: list[tuple[str, Path]]) -> pd.DataFrame | None:
        frames = []
        for label, root in roots:
            for p in root.rglob("*__ns3_prr.csv"):
                name = p.name.removesuffix("__ns3_prr.csv")
                m = NAME_RE.match(name + ".csv")
                if m is None:
                    continue
                frames.append(pd.read_csv(p).assign(label=label, method=m["method"], scenario=m["scenario"]))
        if not frames:
            return None
        df = pd.concat(frames, ignore_index=True)
        out = df.groupby(["label", "method", "scenario", "kind", "dist_from_m"], sort=True)[["sent", "received"]].sum()
        out["prr"] = (out["received"] / out["sent"]).round(4)
        return out.reset_index()

    @staticmethod
    def markdown(table: pd.DataFrame) -> str:
        def rate(v: Any) -> str:
            return "-" if pd.isna(v) else f"{v:.4f}"

        cols = [
            ("label", lambda r: str(r["label"])),
            ("方式", lambda r: BASE_LABELS.get(r["base"], r["base"]) if r["method"] in BASE_LABELS else r["method"]),
            ("場面", lambda r: f"{r['sym']} {r['scenario']}" if r["sym"] != r["scenario"] else r["scenario"]),
            ("run", lambda r: f"{r['runs']}"),
            (
                "必須の達成率（必須だけ）",
                lambda r: f"{rate(r['mlc_rate'])}（{r['mlc_completed']:.0f}/{r['mlc_total']:.0f}）",
            ),
            (
                "回避の達成率（回避だけ）",
                lambda r: f"{rate(r['avoid_rate'])}（{r['avoid_completed']:.0f}/{r['avoid_total']:.0f}）",
            ),
            ("必須＋回避の達成率", lambda r: rate(r["combined_rate"])),
            ("衝突", lambda r: f"{r['collisions']:.0f}"),
            ("入れなかった車", lambda r: f"{r['canceled']:.0f}"),
            ("平均旅行時間 [s]", lambda r: f"{r['avg_travel_time_mean']:.1f}"),
            (
                "検査（重なり・すり抜け・往復・端の停止・急ブレーキ）",
                lambda r: "・".join(
                    "-" if pd.isna(r[c]) else f"{r[c]:.0f}"
                    for c in ("occupied", "pass_through", "reversals", "lane_end", "ebrake")
                ),
            ),
            (
                "1 m/s 未満の最長・20 s 超",
                lambda r: f"{r['stop_max']:.1f}・{r['stop_over20']:.0f}" if pd.notna(r["stop_max"]) else "-",
            ),
        ]
        lines = ["| " + " | ".join(c for c, _ in cols) + " |", "|" + "---|" * len(cols)]
        for _, row in table.iterrows():
            lines.append("| " + " | ".join(fn(row) for _, fn in cols) + " |")
        return "\n".join(lines) + "\n"


class Margin:
    """要求の開始位置（ACTIVATION_MARGIN）を変えた run（方式 v2-am<値>・v2-noyield-pos-am<値>）を，既定の 500 m の run と
    並べる。500 m の点は，同じ場面・同じ方式の本番の run のうち，開始位置を変えた run と同じ seed のものだけを使う。"""

    METHOD_RE = re.compile(r"^(?P<base>v2|v2-noyield-pos)-am(?P<am>\d+)$")
    DEFAULT = 500

    @classmethod
    def table(cls, runs: pd.DataFrame) -> pd.DataFrame | None:
        parsed = runs["method"].str.extract(cls.METHOD_RE)
        varied = runs[parsed["am"].notna()].assign(margin=parsed["am"].dropna().astype(int))
        if varied.empty:
            return None
        seeds = set(varied["seed"])
        default = runs[
            runs["method"].isin(BASE_LABELS)
            & runs["scenario"].isin(set(varied["scenario"]))
            & runs["seed"].isin(seeds)
        ].assign(margin=cls.DEFAULT)
        both = pd.concat([varied, default], ignore_index=True)
        g = both.groupby(["scenario", "base", "margin"], sort=True)
        out = g[["mlc_completed", "mlc_total", "avoid_completed", "avoid_total"]].sum(min_count=1)
        out.insert(0, "runs", g.size())
        out["combined_rate"] = (
            (out["mlc_completed"] + out["avoid_completed"].fillna(0))
            / (out["mlc_total"] + out["avoid_total"].fillna(0))
        ).round(4)
        out["avg_travel_time_mean"] = g["avg_travel_time"].mean().round(3)
        out["collisions"] = g["collisions"].sum(min_count=1)
        out = out.reset_index()
        out.insert(1, "sym", out["scenario"].map(lambda s: ENV_SYMBOLS.get(s) or COND_SYMBOLS.get(s) or s))
        return out


class LocalLoss:
    """局所的なロスの指標（10/21 の先生のコメント）。通信路（上り・下り・車車間）ごとに，平均の届く割合では見えない
    「まとまって落ちる」「届かないリンクがある」「使おうとした情報が無い」を表にする。

    列（v2/comm.py の LinkStats.row と stats の列から作る）::

        sends               リンク（送信者と受信者の組）ごとの送信の延べ数
        prr                 届いた割合。送信数で重みを付けて足してから割る
        loss_in_1s_runs     落ちた送信のうち，1 s 以上続けて落ちたランに入った割合。落ちた数で重みを付ける
        ipg_ge_1s_mean      届く間隔が 1 s 以上あいた割合（run ごとの値の平均）
        ipg_p999_s_max      届く間隔の 99.9 % 点 [s] の最大（run の中で最も悪い値）
        link_prr_p10_mean   リンクごとの届いた割合の 10 % 点（悪い方から 1 割のリンク。run ごとの値の平均）
        link_prr_min        リンクごとの届いた割合の最小（全 run で最も悪いリンク）
        miss_rate           使おうとした情報が無かった割合（問い合わせの数で重みを付ける）
        mean_age_s_mean     使った情報の平均の古さ [s]（run ごとの値の平均）
    """

    @staticmethod
    def table(runs: pd.DataFrame, by: list[str]) -> pd.DataFrame | None:
        sub = runs[runs["comm"] != "ideal"]
        rows: list[dict[str, Any]] = []
        for keys, g in sub.groupby(by, sort=True, dropna=False):
            key_vals = keys if isinstance(keys, tuple) else (keys,)
            for link in LINKS:
                cols = [f"{link}_link_sends", f"{link}_link_prr"]
                if any(c not in g for c in cols):
                    continue
                ok = g[cols].notna().all(axis=1) & (g[f"{link}_link_sends"] > 0)
                if not ok.any():
                    continue
                d = g[ok]
                sends = d[f"{link}_link_sends"]
                lost = sends * (1 - d[f"{link}_link_prr"])
                frac = d[f"{link}_loss_in_1s_runs"].fillna(0) if f"{link}_loss_in_1s_runs" in d else lost * 0
                queries = g[f"{link}_queries"].fillna(0) if f"{link}_queries" in g else None
                row = dict(zip(by, key_vals, strict=True))
                row.update(
                    link=link,
                    runs=int(ok.sum()),
                    sends=float(sends.sum()),
                    prr=float((sends * d[f"{link}_link_prr"]).sum() / sends.sum()),
                    loss_in_1s_runs=float((lost * frac).sum() / lost.sum()) if lost.sum() > 0 else None,
                    ipg_ge_1s_mean=LocalLoss.col(d, f"{link}_ipg_ge_1s", "mean"),
                    ipg_p999_s_max=LocalLoss.col(d, f"{link}_ipg_p999_s", "max"),
                    link_prr_p10_mean=LocalLoss.col(d, f"{link}_link_prr_p10", "mean"),
                    link_prr_min=LocalLoss.col(d, f"{link}_link_prr_min", "min"),
                    miss_rate=(
                        float((queries * g[f"{link}_miss_rate"].fillna(0)).sum() / queries.sum())
                        if queries is not None and queries.sum() > 0
                        else None
                    ),
                    mean_age_s_mean=LocalLoss.col(d, f"{link}_mean_age_s", "mean"),
                )
                rows.append(row)
        if not rows:
            return None
        return pd.DataFrame(rows).round(5)

    @staticmethod
    def col(d: pd.DataFrame, name: str, how: str) -> float | None:
        if name not in d or d[name].notna().sum() == 0:
            return None
        return float(getattr(d[name], how)())

    @staticmethod
    def markdown(tab: pd.DataFrame) -> str:
        """方式ごと（場面と Q を通算）の表。リンクを横に並べる。"""

        def pct(v: Any) -> str:
            return "-" if v is None or pd.isna(v) else f"{100 * v:.2f}"

        head = ["label", "method", "runs"]
        metrics = [
            ("prr", "届いた割合"),
            ("loss_in_1s_runs", "1 s 以上続けて落ちた割合"),
            ("link_prr_p10_mean", "リンクの届いた割合の 10 % 点"),
            ("miss_rate", "情報が無かった割合"),
        ]
        cols = [f"{LINKS[link]} {label}" for _, label in metrics for link in LINKS]
        lines = [
            "# 局所的なロスの指標（方式ごと，場面と Q を通算。単位は %）",
            "",
            "| " + " | ".join(head + cols) + " |",
            "|" + "---|" * (len(head) + len(cols)),
        ]
        for (label, method), g in tab.groupby(["label", "method"], sort=True):
            by_link = {r["link"]: r for _, r in g.iterrows()}
            runs = max(int(r["runs"]) for r in by_link.values())
            cells = [str(label), str(method), str(runs)]
            for key, _ in metrics:
                for link in LINKS:
                    cells.append(pct(by_link[link][key]) if link in by_link else "-")
            lines.append("| " + " | ".join(cells) + " |")
        return "\n".join(lines) + "\n"


class Checks:
    """評価運用SOP の 4 節（実行後のサニティチェック）に当たる確認を checks.md に書く。"""

    @staticmethod
    def write(runs: pd.DataFrame, skipped: list[str], expect: dict[str, int], path: Path) -> list[str]:
        lines = ["# 集計の確認（aggregate_tsk181.py）", ""]
        problems: list[str] = []
        lines += ["## run の数", "", "| label | run | 期待 |", "|---|---|---|"]
        for label, n in runs.groupby("label").size().items():
            exp = expect.get(str(label))
            mark = "" if exp is None or exp == n else " ← 期待と違う"
            if mark:
                problems.append(f"{label} の run が {n} 本（期待 {exp}）")
            lines.append(f"| {label} | {n} | {exp if exp is not None else '-'}{mark} |")
        lines += ["", "## 版", ""]
        for label, sub in runs.groupby("label"):
            gits = sorted({str(x) for x in sub["git"].dropna()})
            dirty = int(sub["dirty"].fillna(False).astype(bool).sum())
            lines.append(f"- {label}: 版 {gits or ['不明']}，未コミットのまま回した run {dirty}")
            if len(gits) > 1 or dirty:
                problems.append(f"{label}: 版が 1 つでないか，未コミットのまま回した run がある")
        lines += ["", "## 0 のはずの数が 0 でない run", ""]
        nonzero = runs[(runs[COUNT_CHECKS].fillna(0) > 0).any(axis=1)]
        if nonzero.empty:
            lines.append("なし")
        else:
            cols = ["label", "method", "scenario", "q", "f", "seed", *COUNT_CHECKS]
            lines.append(Checks.md_table(nonzero[cols]))
            problems.append(f"0 のはずの数が 0 でない run が {len(nonzero)} 本")
        lines += Checks.avoid_uncounted(runs, problems)
        missing_log = runs[~runs["log_found"]]
        lines += ["", f"## ログが見つからない run: {len(missing_log)} 本", ""]
        lines += [
            f"- {r.label}: {r.method}__{r.scenario}__Q{r.q}__f{r.f}__s{r.seed}"
            for r in missing_log.head(30).itertuples()
        ]
        if len(missing_log):
            problems.append(f"ログが見つからない run が {len(missing_log)} 本（現実性の検査が数えられていない）")
        lines += ["", f"## 読めなかったファイル: {len(skipped)} 件", ""] + [f"- {s}" for s in skipped[:30]]
        path.write_text("\n".join(lines) + "\n")
        return problems

    @staticmethod
    def avoid_uncounted(runs: pd.DataFrame, problems: list[str]) -> list[str]:
        """封鎖のある run の，回避の要求の数え漏れ（sidecar の要求数 − 本体 CSV の avoid_total）。

        数えられなかった回避がどうなったかは本体 CSV に無いので，同じ run の「終わりに封鎖の車線に残った車」と
        衝突が 0 かを並べる。どちらも 0 なら，数えられなかった回避も全部完了している。
        """
        lines = ["", "## 回避の要求の数え漏れ（封鎖のある run）", ""]
        obs = runs[runs["avoid_requests"].notna()] if "avoid_requests" in runs else runs.iloc[0:0]
        if obs.empty:
            return [*lines, "封鎖のある run なし"]
        unc = obs["avoid_uncounted"].fillna(0)
        open_end = (obs["avoid_stuck_end"].fillna(0) > 0) | (obs["collisions"].fillna(0) > 0)
        lines.append(
            f"- 数えられなかった数の合計 {unc.sum():g} / sidecar の要求数 {obs['avoid_requests'].sum():g}，"
            f"数え漏れのある run {int((unc > 0).sum())} / {len(obs)} 本"
        )
        lines.append(
            f"- 数え漏れがあり，終わりに封鎖の車線に残った車か衝突がある run: {int(((unc > 0) & open_end).sum())} 本"
        )
        lines.append(f"- 数えられなかった数が負の run: {int((unc < 0).sum())} 本")
        g = (
            obs.assign(has_unc=(unc > 0).astype(int))
            .groupby(["label", "method", "scenario"], sort=True)
            .agg(
                runs=("seed", "size"),
                uncounted=("avoid_uncounted", "sum"),
                requests=("avoid_requests", "sum"),
                runs_uncounted=("has_unc", "sum"),
                stuck_end=("avoid_stuck_end", "sum"),
                collisions=("collisions", "sum"),
            )
            .reset_index()
        )
        lines += ["", Checks.md_table(g)]
        if ((unc > 0) & open_end).any():
            problems.append("回避の数え漏れがあり，終わりに封鎖の車線に残った車か衝突がある run がある（checks.md）")
        if (unc < 0).any():
            problems.append("回避の数えられなかった数が負の run がある（checks.md）")
        return lines

    @staticmethod
    def md_table(df: pd.DataFrame) -> str:
        def cell(v: Any) -> str:
            if pd.isna(v):
                return "-"
            return f"{v:g}" if isinstance(v, float) else str(v)

        head = "| " + " | ".join(map(str, df.columns)) + " |"
        rows = ["| " + " | ".join(cell(v) for v in r) + " |" for r in df.itertuples(index=False)]
        return "\n".join([head, "|" + "---|" * len(df.columns), *rows])


class Figures:
    """図（PNG）。色は dataviz スキルの既定の並び（青・橙・アクア・黄）。2 本以上の線には凡例と線の端の名前を付ける。"""

    COLORS: ClassVar[list[str]] = ["#257de0", "#f47230", "#00b894", "#f2a600"]
    MARKERS: ClassVar[list[str]] = ["o", "s", "^", "D"]
    INK = "#1f1f1f"
    MUTED = "#6b6b6b"
    GRID = "#e6e6e6"

    def __init__(self, out_dir: Path) -> None:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        self.plt = plt
        self.out_dir = out_dir
        out_dir.mkdir(parents=True, exist_ok=True)
        plt.rcParams.update(
            {
                "axes.edgecolor": self.MUTED,
                "axes.labelcolor": self.INK,
                "xtick.color": self.MUTED,
                "ytick.color": self.MUTED,
                "axes.grid": True,
                "grid.color": self.GRID,
                "grid.linewidth": 0.6,
                "axes.spines.top": False,
                "axes.spines.right": False,
                "font.size": 9,
            }
        )

    def _end_labels(self, ax: Any, ends: list[tuple[float, float, str]]) -> None:
        """線の端に名前を書く。近い名前は縦に 10 pt 以上離す。"""
        if len(ends) < 2:
            return
        ax.figure.canvas.draw()
        to_px = ax.transData.transform
        px_per_pt = ax.figure.dpi / 72.0
        placed: list[float] = []
        for xv, yv, text in sorted(ends, key=lambda e: e[1]):
            y_px = to_px((xv, yv))[1]
            target = y_px if not placed else max(y_px, placed[-1] + 10 * px_per_pt)
            placed.append(target)
            ax.annotate(
                text,
                (xv, yv),
                xytext=(5, (target - y_px) / px_per_pt),
                textcoords="offset points",
                fontsize=7,
                color=self.INK,
                va="center",
                annotation_clip=False,
            )

    def _panels(self, n: int) -> tuple[Any, list[Any]]:
        cols = min(n, 4)
        rows = math.ceil(n / cols)
        fig, axes = self.plt.subplots(rows, cols, figsize=(3.0 * cols, 2.5 * rows), squeeze=False, sharey=True)
        flat = list(axes.flat)
        for ax in flat[n:]:
            ax.set_visible(False)
        return fig, flat[:n]

    def lines(
        self,
        data: pd.DataFrame,
        panel: str,
        panel_order: list[str],
        x: str,
        y: str,
        series: str,
        series_labels: dict[str, str],
        xlabel: str,
        ylabel: str,
        fname: str,
        title: str,
        short_labels: dict[str, str] | None = None,
        rate: bool = False,
    ) -> Path | None:
        """panel ごとに，series ごとの線（x に対する y）を描く。rate なら縦軸を 1.01 で止める。"""
        short_labels = short_labels or {}
        panels = [p for p in panel_order if p in set(data[panel])]
        if not panels or data[y].notna().sum() == 0:
            return None
        fig, axes = self._panels(len(panels))
        series_keys = [s for s in series_labels if s in set(data[series])]
        for ax, p in zip(axes, panels, strict=True):
            sub = data[data[panel] == p]
            ends: list[tuple[float, float, str]] = []
            for i, s in enumerate(series_keys):
                d = sub[sub[series] == s].sort_values(x)
                if d.empty or d[y].notna().sum() == 0:
                    continue
                # 先の系列を上に描く（値が重なっても提案の線が隠れない）。形（丸・四角…）でも見分けられるようにする
                ax.plot(
                    d[x],
                    d[y],
                    color=self.COLORS[i],
                    marker=self.MARKERS[i],
                    linewidth=1.5,
                    markersize=5 if i == 0 else 6,
                    markeredgecolor="white",
                    markeredgewidth=0.8,
                    label=series_labels[s],
                    zorder=10 - i,
                )
                last = d.dropna(subset=[y]).iloc[-1]
                ends.append((float(last[x]), float(last[y]), short_labels.get(s, series_labels[s])))
            if rate:
                lo = float(sub[y].min()) if sub[y].notna().any() else 0.9
                ax.set_ylim(min(0.9, lo - 0.02), 1.01)
            self._end_labels(ax, ends)
            ax.set_title(p, fontsize=9, color=self.INK)
            ax.set_xlabel(xlabel)
        axes[0].set_ylabel(ylabel)
        handles, labels = axes[0].get_legend_handles_labels()
        if len(series_keys) >= 2 and handles:
            fig.legend(
                handles, labels, loc="upper center", ncol=len(handles), frameon=False, bbox_to_anchor=(0.5, 1.0)
            )
        fig.suptitle(title, y=1.06 if len(series_keys) >= 2 else 1.0, fontsize=10, color=self.INK)
        fig.tight_layout()
        path = self.out_dir / fname
        fig.savefig(path, dpi=150, bbox_inches="tight")
        self.plt.close(fig)
        return path


class Plots:
    """どの図を描くか。"""

    @staticmethod
    def panel_name(row: pd.Series) -> str:
        return f"{row['sym']} {row['scenario']}" if row["sym"] != row["scenario"] else str(row["scenario"])

    @classmethod
    def ideal(cls, fig: Figures, by_q: pd.DataFrame) -> list[Path]:
        made: list[Path] = []
        ideal = by_q[by_q["method"].isin(BASE_LABELS)].copy()
        if ideal.empty:
            return made
        ideal["panel"] = ideal.apply(cls.panel_name, axis=1)
        groups = {
            "env5": list(ENV_SYMBOLS),
            "obstacle7": [c.scenario for c in CONDITIONS],
            "realjct": ["hakozaki", "itabashi", "kosuge"],
        }
        for name, scenarios in groups.items():
            sub = ideal[ideal["scenario"].isin(scenarios)]
            if sub.empty:
                continue
            order = [
                cls.panel_name(r)
                for _, r in sub.drop_duplicates("scenario")
                .set_index("scenario")
                .loc[[s for s in scenarios if s in set(sub["scenario"])]]
                .reset_index()
                .iterrows()
            ]
            for y, ylabel, tag in (
                ("combined_rate", "Completion rate (mandatory + avoidance)", "rate"),
                ("avg_travel_time_mean", "Mean travel time [s]", "travel_time"),
            ):
                p = fig.lines(
                    sub,
                    "panel",
                    order,
                    "q",
                    y,
                    "base",
                    BASE_LABELS,
                    "Inflow Q [veh/h]",
                    ylabel,
                    f"{name}_{tag}_vs_q.png",
                    f"{name}: {ylabel} vs Q (f and seeds pooled)",
                    short_labels=BASE_SHORT,
                    rate=(tag == "rate"),
                )
                if p:
                    made.append(p)
        return made

    @classmethod
    def tc(cls, fig: Figures, runs: pd.DataFrame) -> list[Path]:
        sub = runs[runs["tc"].notna()].copy()
        if sub.empty:
            return []
        sub["mode"] = sub["own_clock"].map({True: "own", False: "aligned"})
        g = sub.groupby(["scenario", "sym", "tc", "mode"])[
            ["mlc_completed", "mlc_total", "avoid_completed", "avoid_total"]
        ].sum()
        g["combined_rate"] = (g["mlc_completed"] + g["avoid_completed"]) / (g["mlc_total"] + g["avoid_total"])
        g = g.reset_index()
        g["panel"] = g.apply(cls.panel_name, axis=1)
        order = sorted(set(g["panel"]))
        p = fig.lines(
            g,
            "panel",
            order,
            "tc",
            "combined_rate",
            "mode",
            {"aligned": "Aligned reports", "own": "Own-clock reports"},
            "Tc [s]",
            "Completion rate (mandatory + avoidance)",
            "tc_rate.png",
            "Completion rate vs Tc (Q, f, seeds pooled)",
            short_labels={"aligned": "Aligned", "own": "Own clock"},
            rate=True,
        )
        return [p] if p else []

    TAG_RE = re.compile(
        r"^v2-(?P<fam>s|ic|iul|idl|iv2v)-(?P<kind>[dlg])(?P<val>[0-9.]+)(?:-b(?P<b>[0-9.]+))?(?:-ttl(?P<ttl>[0-9.]+))?$"
    )
    FAMILY_LABELS: ClassVar[dict[str, str]] = {
        "s": "All links",
        "ic": "Uplink + downlink",
        "iv2v": "V2V",
        "iv2v-ttl": "V2V (TTL 1.0 s)",
        "iul": "Uplink",
        "idl": "Downlink",
    }

    @classmethod
    def stat(cls, fig: Figures, runs: pd.DataFrame) -> list[Path]:
        made: list[Path] = []
        parsed = runs["method"].str.extract(cls.TAG_RE)
        sub = runs.join(parsed)[parsed["fam"].notna()].copy()
        if sub.empty:
            return made
        sub["val"] = sub["val"].astype(float)
        sub["family"] = sub["fam"].where(sub["ttl"].isna(), sub["fam"] + "-ttl")
        for kind, xlabel, fams in (
            ("d", "Delay [s]", ["s", "ic", "iv2v", "iv2v-ttl"]),
            ("l", "Loss rate", ["s", "iul", "idl", "iv2v"]),
        ):
            d = sub[sub["kind"] == kind]
            if d.empty:
                continue
            g = d.groupby(["scenario", "sym", "family", "val"])[
                ["mlc_completed", "mlc_total", "avoid_completed", "avoid_total"]
            ].sum()
            g["combined_rate"] = (g["mlc_completed"] + g["avoid_completed"]) / (g["mlc_total"] + g["avoid_total"])
            g = g.reset_index()
            g["panel"] = g.apply(cls.panel_name, axis=1)
            labels = {f: cls.FAMILY_LABELS[f] for f in fams}
            p = fig.lines(
                g,
                "panel",
                sorted(set(g["panel"])),
                "val",
                "combined_rate",
                "family",
                labels,
                xlabel,
                "Completion rate (mandatory + avoidance)",
                f"stat_{'delay' if kind == 'd' else 'loss'}_rate.png",
                f"Completion rate vs {xlabel.split()[0].lower()} (Q and seeds pooled)",
                rate=True,
            )
            if p:
                made.append(p)
        return made

    @classmethod
    def margin(cls, fig: Figures, tab: pd.DataFrame | None) -> list[Path]:
        """要求の開始位置ごとの達成率と平均旅行時間（場面ごとのパネル，方式ごとの線。Q・f・seed 通算）。"""
        if tab is None:
            return []
        d = tab.copy()
        d["panel"] = d.apply(cls.panel_name, axis=1)
        order = sorted(set(d["panel"]))
        made: list[Path] = []
        for y, ylabel, fname, rate in (
            ("combined_rate", "Completion rate (mandatory + avoidance)", "margin_rate.png", True),
            ("avg_travel_time_mean", "Average travel time [s]", "margin_travel_time.png", False),
        ):
            p = fig.lines(
                d,
                "panel",
                order,
                "margin",
                y,
                "base",
                BASE_LABELS,
                "Activation margin [m]",
                ylabel,
                fname,
                f"{ylabel.split(' [')[0]} vs activation margin (Q, f and seeds pooled)",
                short_labels=BASE_SHORT,
                rate=rate,
            )
            if p:
                made.append(p)
        return made

    @classmethod
    def local_loss(cls, fig: Figures, tab_q: pd.DataFrame | None, runs: pd.DataFrame) -> list[Path]:
        """ns-3 の方式ごとに，続けて落ちた割合と情報が無かった割合を Q に対して描く（場面ごとのパネル，リンクごとの線）。"""
        if tab_q is None:
            return []
        made: list[Path] = []
        ns3_methods = sorted(set(runs.loc[runs["comm"] == "ns3", "method"]))
        for method in ns3_methods:
            d = tab_q[tab_q["method"] == method].copy()
            if d.empty:
                continue
            d["sym"] = d["scenario"].map(lambda s: ENV_SYMBOLS.get(s) or COND_SYMBOLS.get(s) or s)
            d["panel"] = d.apply(cls.panel_name, axis=1)
            order = sorted(set(d["panel"]))
            for y, ylabel, short in (
                ("loss_in_1s_runs", "Share of losses in runs >= 1 s", "loss_runs"),
                ("miss_rate", "Share of lookups with no info", "miss"),
            ):
                p = fig.lines(
                    d,
                    "panel",
                    order,
                    "q",
                    y,
                    "link",
                    LINKS,
                    "Inflow Q [veh/h]",
                    ylabel,
                    f"local_{short}_{method}.png",
                    f"{method}: {ylabel.lower()} (f and seeds pooled)",
                )
                if p:
                    made.append(p)
        return made

    @classmethod
    def ns3_prr(cls, fig: Figures, prr: pd.DataFrame | None) -> list[Path]:
        if prr is None:
            return []
        g = prr.groupby(["kind", "dist_from_m"])[["sent", "received"]].sum().reset_index()
        g["prr"] = g["received"] / g["sent"]
        g["panel"] = "all runs"
        p = fig.lines(
            g,
            "panel",
            ["all runs"],
            "dist_from_m",
            "prr",
            "kind",
            {"uplink": "Uplink", "downlink": "Downlink", "v2v": "V2V"},
            "Distance [m] (50 m bins)",
            "Packet reception ratio",
            "ns3_prr_by_distance.png",
            "ns-3: reception ratio by distance",
        )
        return [p] if p else []


def parse_pairs(items: list[str], what: str) -> list[tuple[str, str]]:
    pairs = []
    for item in items:
        k, sep, v = item.partition("=")
        if not sep or not k or not v:
            raise SystemExit(f"--{what} は 名前=値 で指定してください（受け取り: {item!r}）")
        pairs.append((k, v))
    return pairs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--runs", action="append", default=[], required=True, metavar="名前=フォルダ")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--alias", action="append", default=[], metavar="元の方式=方式")
    ap.add_argument("--expect", action="append", default=[], metavar="名前=本数", help="label ごとの期待の run 数")
    ap.add_argument("--no-figures", action="store_true")
    args = ap.parse_args()

    roots = [(k, Path(v).expanduser()) for k, v in parse_pairs(args.runs, "runs")]
    alias = dict(parse_pairs(args.alias, "alias"))
    expect = {k: int(v) for k, v in parse_pairs(args.expect, "expect")}
    runs, reqs, skipped = Collect.runs(roots, alias)
    out: Path = args.out
    out.mkdir(parents=True, exist_ok=True)
    runs.to_csv(out / "runs.csv", index=False)
    by_q = Tables.group(runs, reqs, ["label", "base", "method", "scenario", "q"])
    by_q.insert(4, "sym", by_q["scenario"].map(lambda s: ENV_SYMBOLS.get(s) or COND_SYMBOLS.get(s) or s))
    by_q.to_csv(out / "by_q.csv", index=False)
    by_sc = Tables.group(runs, reqs, ["label", "base", "method", "scenario"])
    by_sc.insert(4, "sym", by_sc["scenario"].map(lambda s: ENV_SYMBOLS.get(s) or COND_SYMBOLS.get(s) or s))
    by_sc.to_csv(out / "by_scenario.csv", index=False)
    (out / "by_scenario.md").write_text(Tables.markdown(by_sc))
    comm = Tables.comm(runs, ["label", "method", "scenario"])
    if comm is not None:
        comm.to_csv(out / "comm.csv", index=False)
    margin = Margin.table(runs)
    if margin is not None:
        margin.to_csv(out / "margin.csv", index=False)
    local = LocalLoss.table(runs, ["label", "method", "scenario"])
    local_q = LocalLoss.table(runs, ["label", "method", "scenario", "q"])
    if local is not None and local_q is not None:
        local.to_csv(out / "local_loss.csv", index=False)
        local_q.to_csv(out / "local_loss_by_q.csv", index=False)
        overall = LocalLoss.table(runs, ["label", "method"])
        if overall is not None:
            (out / "local_loss.md").write_text(LocalLoss.markdown(overall))
    prr = Tables.ns3_prr_by_dist(roots)
    if prr is not None:
        prr.to_csv(out / "ns3_prr_by_dist.csv", index=False)
    problems = Checks.write(runs, skipped, expect, out / "checks.md")
    made: list[Path] = []
    if not args.no_figures:
        fig = Figures(out / "figures")
        made += Plots.ideal(fig, by_q) + Plots.tc(fig, runs) + Plots.stat(fig, runs) + Plots.ns3_prr(fig, prr)
        made += Plots.local_loss(fig, local_q, runs) + Plots.margin(fig, margin)
    print(f"[aggregate_tsk181] run {len(runs)} 本 → {out}（図 {len(made)} 枚）")
    for p in problems:
        print(f"  確認: {p}")


if __name__ == "__main__":
    main()
