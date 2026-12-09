"""要求個票（``<名前>__requests.csv``）の読み込みと、条件ごとの集計（完了までの時間・1 m/s 未満だった時間）。

compare_noyield.py と aggregate.py が共有する。
"""

from __future__ import annotations

from pathlib import Path

import pandas as pd

STOP_OVER_S = 20.0  # [s] stopped_time がこれを超えた要求を stop_over20 に数える


class RequestStats:
    """活性化した要求だけを対象に、``by`` ごとの t_p50・t_p90・stop_max・stop_over20 を求める。"""

    NUMERIC = (
        "activation_time",
        "completion_time",
        "deadline_pos",
        "completion_pos",
        "hold_steps",
        "min_speed",
        "stopped_time",
    )
    COLUMNS = ("t_p50", "t_p90", "stop_max", "stop_over20")

    @classmethod
    def read(cls, path: Path) -> pd.DataFrame:
        """個票 CSV を読み、数値列を数値にそろえ、活性化した要求だけにする。

        空欄や未完了の値は NaN。stopped_time 列が無い CSV（列を足す前の出力）は、その列を全行 NaN にする。
        """
        df = pd.read_csv(path)
        for col in cls.NUMERIC:
            if col not in df.columns:
                df[col] = float("nan")
            df[col] = pd.to_numeric(df[col], errors="coerce")
        return df[df["activation_time"].notna()]

    @classmethod
    def summarize(cls, reqs: pd.DataFrame, by: list[str]) -> pd.DataFrame:
        """``by`` を添字に、COLUMNS の 4 列を返す。

        t_p50・t_p90 は締切内に完了した要求の（完了時刻 − 活性化時刻）の中央値・90%点 [s]。
        stop_max は stopped_time の最大 [s]、stop_over20 は stopped_time が STOP_OVER_S を超えた要求の数。
        stopped_time が全て欠損のグループでは stop_max は NaN、stop_over20 も NaN（0 と区別する）。
        """
        done = reqs[reqs["completed_in_time"].astype(str) == "True"]
        duration = (done["completion_time"] - done["activation_time"]).rename("duration")
        gd = duration.groupby([done[c] for c in by])
        out = pd.DataFrame({"t_p50": gd.quantile(0.5), "t_p90": gd.quantile(0.9)})
        out.index = out.index.set_names(by)
        stop = reqs["stopped_time"]
        gs = stop.groupby([reqs[c] for c in by])
        known = gs.count() > 0
        out = out.join(pd.DataFrame({"stop_max": gs.max()}), how="outer")
        over = (stop > STOP_OVER_S).groupby([reqs[c] for c in by]).sum().where(known)
        out["stop_over20"] = over
        return out[list(cls.COLUMNS)]
