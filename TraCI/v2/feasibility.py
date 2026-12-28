"""現実の車にできない動きの検査（観測のみ。挙動は変えない）。

SUMO の車線変更は 1 step で終わり、TraCI の changeLane は lane change mode 0 だと SUMO の安全確認を経ずに実行される。
そのため、車体が重なる位置への車線変更や、横に重なった 2 台が互いの車線へ移る「すり抜け」も通ってしまう
（SUMO はこれを衝突と数えないことがある）。毎 step の車線と縦位置を前 step と比べて、その回数を数える。
車線を移ってから LC_REVERSAL_WINDOW 秒以内に元の車線へ戻った回数も数える（現実の車は 1 回目の車線変更が終わる前に
戻れない）。同じ時間のうちに元の車線ではない車線へさらに移った回数と、そのうち次の step で移った回数も数える（同じ理由で、
現実の車は続けて 2 車線を移れない）。待っている操作を持たずにルートへ続かない車線にいた車も数える（その車線の終わりで
止まってしまうため）。前の車との車間が最小車間距離を割った回数も数える（SUMO は車体が重なったときだけ衝突と判定する
設定で起動するので，割っただけのことは衝突に入らない）。
"""

from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from v2.constants import LC_REVERSAL_WINDOW, TIME_STEP, VEH_LENGTH
from v2.layer2.clc import Clc

if TYPE_CHECKING:
    from v2.v2_cav import V2CAV

# 本線 edge 上の車の (車線インデックス, 縦位置〔前端〕)
LanePositions = dict[str, tuple[int, float]]

# [m] 車間（minGap 控除済み）がこれより小さいときだけ最小車間距離を割ったと数える（SUMO が衝突の判定に使う NUMERICAL_EPS と同じ）
MIN_GAP_EPS: float = 1e-3


class Feasibility:
    """車線変更の現実性の検査（状態を持たない静的ロジック）。"""

    @staticmethod
    def count_violations(prev: LanePositions, cur: LanePositions) -> tuple[int, int]:
        """前 step と今 step の (車線, 縦位置) から、(車体が重なる位置への車線変更の数, すり抜けの数) を返す。

        - 重なり: 車線を移った車の車体（前端から VEH_LENGTH）が、移った先の車線の別の車の車体と縦に重なる。
        - すり抜け: 2 車線の間で逆向きに移った 2 台が、移る前に縦に重なっていた（車体が互いを通り抜ける）。
        どちらも本線 edge 上にいる車どうしだけを見る（車線インデックスは edge ごとの番号のため）。
        """
        moved = {vid: (prev[vid][0], lane) for vid, (lane, _) in cur.items() if vid in prev and prev[vid][0] != lane}
        by_lane: dict[int, list[tuple[str, float]]] = {}
        for vid, (lane, pos) in cur.items():
            by_lane.setdefault(lane, []).append((vid, pos))
        overlap = 0
        for vid, (_, to_lane) in moved.items():
            pos = cur[vid][1]
            if any(other != vid and abs(p - pos) < VEH_LENGTH for other, p in by_lane.get(to_lane, [])):
                overlap += 1
        crossing = 0
        items = list(moved.items())
        for i, (a, (from_a, to_a)) in enumerate(items):
            for b, (from_b, to_b) in items[i + 1 :]:
                if from_a == to_b and to_a == from_b and abs(prev[a][1] - prev[b][1]) < VEH_LENGTH:
                    crossing += 1
        return overlap, crossing


@dataclass
class LaneChangeReversals:
    """車線を移ってから LC_REVERSAL_WINDOW 秒以内に元の車線へ戻った回数（観測のみ。本線 edge 上の車線変更だけを見る）。"""

    last_change: dict[str, tuple[int, float]] = field(default_factory=dict)  # 車 -> (直前の車線変更で出た車線, 時刻)
    count: int = 0

    def update(self, prev: LanePositions, cur: LanePositions, now: float) -> None:
        """前 step と今 step の車線を比べ、車線を移った車ごとに、直前の車線変更で出た車線へすぐ戻ったかを数える。"""
        for vid, (lane, _) in cur.items():
            if vid not in prev or prev[vid][0] == lane:
                continue
            last = self.last_change.get(vid)
            if last is not None and last[0] == lane and now - last[1] <= LC_REVERSAL_WINDOW:
                self.count += 1
            self.last_change[vid] = (prev[vid][0], now)


@dataclass
class ChainedLaneChanges:
    """車線を移ってすぐ、もう 1 回車線を移った回数と車の数（観測のみ。本線 edge 上の車線変更だけを見る）。

    - 次の step: 車線を移った次の step に、また車線を移った（向きは問わない。元の車線へ戻ったものも入る）。
    - 先へ: 車線を移ってから LC_REVERSAL_WINDOW 秒以内に、元の車線ではない車線へさらに移った（続けて 2 車線を移った）。
      元の車線へ戻ったものは LaneChangeReversals が数える。
    """

    last_change: dict[str, tuple[int, float]] = field(default_factory=dict)  # 車 -> (直前の車線変更で出た車線, 時刻)
    next_step: int = 0
    onward: int = 0
    next_step_ids: set[str] = field(default_factory=set)
    onward_ids: set[str] = field(default_factory=set)

    def update(self, prev: LanePositions, cur: LanePositions, now: float) -> None:
        """前 step と今 step の車線を比べ、車線を移った車ごとに、直前の車線変更からの時間と行き先を見て数える。"""
        for vid, (lane, _) in cur.items():
            if vid not in prev or prev[vid][0] == lane:
                continue
            last = self.last_change.get(vid)
            if last is not None:
                elapsed = now - last[1]
                if elapsed <= 1.5 * TIME_STEP:
                    self.next_step += 1
                    self.next_step_ids.add(vid)
                if last[0] != lane and elapsed <= LC_REVERSAL_WINDOW:
                    self.onward += 1
                    self.onward_ids.add(vid)
            self.last_change[vid] = (prev[vid][0], now)

    def summary_line(self) -> str:
        return (
            f"Feasibility: lane changes again in the next step: {self.next_step} "
            f"({len(self.next_step_ids)} vehicles); onward lane changes within {LC_REVERSAL_WINDOW:g} s: "
            f"{self.onward} ({len(self.onward_ids)} vehicles) (observation only)"
        )


@dataclass
class MinGapViolations:
    """前の車との車間が最小車間距離（各車の minGap。``Clc.sumo_min_gap``）を割った回数（観測のみ）。

    各車が毎 step 観測する前の車との距離（getLeader。自車の minGap を控除済み）が −MIN_GAP_EPS より小さいとき，
    割っていると見る。区間の外（ランプ・交差点の中など）の車も含む。同じ車が続けて割っている間は 1 回と数え，
    車の数・車と step の数・最も深く割ったときの値も残す。
    """

    below: set[str] = field(default_factory=set)  # 前の step に割っていた車
    events: int = 0
    vehicle_steps: int = 0
    ids: set[str] = field(default_factory=set)
    deepest: float | None = None  # 最も深く割ったときの（車間 − 最小車間距離）[m]（負の値）

    def update(self, gaps: Iterable[tuple[str, float | None]]) -> None:
        """(車, 前の車との距離〔minGap 控除済み。前の車がいなければ None〕) を今 step の全車について渡す。"""
        now_below: set[str] = set()
        for vid, gap in gaps:
            if gap is None or gap >= -MIN_GAP_EPS:
                continue
            now_below.add(vid)
            self.vehicle_steps += 1
            if vid not in self.below:
                self.events += 1
                self.ids.add(vid)
            if self.deepest is None or gap < self.deepest:
                self.deepest = gap
        self.below = now_below

    def summary_line(self) -> str:
        deepest = "-" if self.deepest is None else f"{self.deepest:.2f}"
        return (
            f"Min gap: times below the minimum gap ({Clc.sumo_min_gap():g} m): {self.events} ({len(self.ids)} vehicles, "
            f"{self.vehicle_steps} vehicle-steps); deepest: {deepest} m (observation only)"
        )


@dataclass
class StrandedVehicles:
    """待っている操作を持たずに、ルートへ続かない車線（加速車線・出口へ抜ける補助車線など）にいた車（観測のみ）。

    車線変更は必須の操作（行き先・障害物の回避・回避のあとの戻り）と任意の車線変更でしか起きない。任意の車線変更を
    使わない既定（``DISCRETIONARY_LC`` = 0）では、通過車がそうした車線へ入るのは回避のときだけで、そのときは戻る操作が
    付くので 0 になるはず。その状態の車が出たら気づけるように、車の数を数える（同じ車は 1 回）。
    """

    ids: set[str] = field(default_factory=set)

    def update(self, active: Iterable["V2CAV"], edge: str) -> None:
        """本線 edge にいる車のうち、操作を持たずにルートへ続かない車線にいる車を記録する（毎 step）。"""
        for veh in active:
            if veh.off_route_without_operation(edge):
                self.ids.add(veh.id)

    @property
    def count(self) -> int:
        return len(self.ids)
