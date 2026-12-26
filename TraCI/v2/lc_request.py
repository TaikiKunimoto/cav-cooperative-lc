"""必須車線変更（LC）要求の統一表現と、早め固定活性化の判定。

要求 = (向き, 目標車線, 締切位置D, 残りLC回数k, 縦位置, 待ち時間)。複数シナリオ（合流M/封鎖B/分流D）を
同じ構造で表す。各車のシナリオ固有値 ``(target_lane, deadline_pos)`` は環境が生成時に与えており、本モジュールは
route 名（r_exit/r_pass）には依存しない。

活性化は「早め固定」: 操作ごとの要求を出し始める位置（``LCOperation.request_from``）を通過し、かつ目標車線に未到達なら活性。
通常の操作は締切の固定マージン手前（``ACTIVATION_MARGIN``。区間の始まりより手前にならない）、突発障害物の回避は障害物の
指定位置のマージン手前（``Obstacle.request_from``。区間の手前の本線でもよい）。
卒論の動的開始位置（渋滞末尾・前倒し）はコア外（システムモデル §4 改訂 / docs/実装計画_EDF統一調停.md §8）。

合流ランプから続く車線（加速車線・補助車線）にいる要求車は、本線へ移る速度まで加速している途中なら ``accelerating`` を
立てる。その間は Layer1 が提供車を割り当てず、Layer2 も車線変更しない（鍵は他の車の提供車選びに使われる）。
次に入る車線の前方・締切の手前に障害物がいる要求車には ``blocked`` を立てる（障害物を越えるまで車線を移らない）。
扱いは ``accelerating`` と同じで、そのうえ整列もしない（締切前の保持だけを続ける）。
"""

from pydantic import BaseModel, ConfigDict

from status.status import CarAction
from v2.constants import (
    CLC_ACCEL,
    COMFORT_DECEL,
    HOLD_END_MARGIN,
    MAX_ACCEL,
    MERGE_SPEED,
    TIME_HEADWAY,
    OBSTACLE_BLOCK,
    MIN_GAP,
    R,
    STAGE_HOLD,
    VEH_LENGTH,
)
from v2.layer2.clc import Clc
from v2.snapshot import Snapshot, VehObs


class LCOperation(BaseModel):
    """車が完了すべき必須LC操作1つ（目標レーン・締切＋早め固定活性化の状態）。非frozen（活性化状態が変わる）。

    車は複数の操作を ``V2CAV.operations`` リストで持ち、未完了のうち最も deadline が近い操作をアクティブとして
    要求を出す。突発障害物の回避もこのリストへ1操作 append され、元の必須LCは保持される。
    完了条件は操作種別で異なる（``is_done``）：本来の目標は「target レーン到達」、回避は「障害物を通過」。
    後者により、退避レーンに到達しても障害物を通過するまで回避操作がアクティブのまま保持され（元の目標操作に
    戻されず）、通過後に元の目標操作が再アクティブになって最終目的地へ復帰できる。
    活性化状態（activated/activation_time）を内包し、待ち時間は wait_time() で求める（散在していた情報を集約）。
    """

    target_lane: int
    deadline_pos: float  # 締切位置 D（回避操作では＝障害物位置）
    # 要求を出し始める縦位置（区間の座標。ここを通過したら活性化する）。通常の操作・戻る操作は ``request_start`` で締切から決め、
    # 回避は ``Obstacle.request_from``（区間の手前の本線にも置ける）
    request_from: float
    is_avoidance: bool = False  # True=突発障害物の回避（障害物 deadline_pos を通過したら完了）/ False=本来の目標
    # True=区間の終端より先にある障害物の回避（deadline_pos＝区間の終端。避ける車線に着いたら締切達成に数える）
    beyond_section: bool = False
    # True=障害物を回避した through 車が本線へ続くレーンへ戻る操作（締切＝本線 edge の終端）。達成率の統計には数えない
    is_return: bool = False
    activated: bool = False  # 活性化窓に初めて入ったら True（早め固定活性化、一度だけ）
    activation_time: float | None = None  # 活性化時刻（待ち時間の起点）
    activation_pos: float | None = None  # 活性化時の縦位置（失敗個票の「発生位置」）
    # 回避の操作を付けた step に、車がもう活性化窓の中にいたときの時刻と縦位置（記録だけに使う）。活性化の記録
    # （V2CAV.update_activation）は操作を付ける前に走るので、付けたその step のうちに移り終えた車は、次の step では
    # 窓の外にいて活性化されない。そのときはこの時刻と位置で活性化を記録する（回避の要求の数え漏れを防ぐ）
    attached_in_window_time: float | None = None
    attached_in_window_pos: float | None = None
    # 締切位置までに目標レーンへ到達（回避は障害物位置を通過）したら True（締切達成率 F3、一度だけ）
    completed_in_time: bool = False
    completion_time: float | None = None  # 締切内完了の時刻（完了余裕 margin 評価用。未完了なら None）
    completion_pos: float | None = None  # 締切内完了時の縦位置（margin = deadline_pos − completion_pos）
    # 締切の手前で待った記録（要求個票用。挙動には使わない）。step 数は、この操作が要求を出している間に
    # 採用された速度の規則で数える（保持＝Layer2 の締切前の保持）
    hold_time: float | None = None  # 保持の上限が初めて採用された時刻（採用されなければ None）
    hold_pos: float | None = None  # そのときの縦位置
    hold_steps: int = 0  # 保持の上限が採用された step 数
    min_speed: float | None = None  # 活性化から完了までの最低速度 [m/s]（完了した step は含めない）
    # 活性化から完了までに速度が YIELD_MIN_SPEED（1 m/s。「譲って止まる」の判定と同じ値）未満だった時間 [s]。
    # min_speed と同じ窓（活性化済みで未完了の step。完了した step は含めない）を 1 step = TIME_STEP ずつ数える
    stopped_time: float = 0.0
    # 回避の操作だけの記録（回避の要求の個票 __avoid_requests.csv 用。挙動には使わない）。回避の完了（completion_*）は
    # 障害物の位置の通過なので、それとは別に、活性化のあと障害物の手前で障害物の車線を初めて出た時刻と縦位置を持つ
    blocked_lane: int | None = None  # 障害物の車線（回避の操作を付けたときの車の車線）
    leave_time: float | None = None
    leave_pos: float | None = None
    leave_min_speed: float | None = None  # 活性化から障害物の車線を出るまでの最低速度 [m/s]（出た step は含めない）

    @staticmethod
    def request_start(deadline_pos: float, margin: float) -> float:
        """締切 ``deadline_pos`` の ``margin`` [m] 手前（区間の始まりより手前にならない）。"""
        return max(0.0, deadline_pos - margin)

    def is_done(self, lane: int | None, lane_pos: float | None) -> bool:
        """この操作が完了したか。回避は障害物位置を通過したら、本来の目標は target レーン到達で完了。"""
        if self.is_avoidance:
            return lane_pos is not None and lane_pos >= self.deadline_pos
        return lane == self.target_lane

    def reached_target_in_time(self, lane: int | None, lane_pos: float | None) -> bool:
        """本来の必須LC（非回避）が締切位置までに目標レーンへ到達したか（締切達成率の判定）。

        回避操作は対象外（締切＝障害物位置で「到達」の意味が異なるため）。締切達成率は spawn 時の
        本来の必須LC（目標レーンへの到達）を提案 vs LC2013 比較の中核指標とするため、本判定に限定する。
        """
        if self.is_avoidance or lane is None or lane_pos is None:
            return False
        return lane == self.target_lane and lane_pos <= self.deadline_pos

    def wait_time(self, sim_time: float) -> float:
        """活性化からの経過（EDF鍵の第2要素。未活性なら 0）。"""
        return sim_time - self.activation_time if self.activation_time is not None else 0.0


class LCRequest(BaseModel):
    """1要求車の必須LC要求。観測値（VehObs）から ``from_obs`` / ``build_all`` で生成する。"""

    model_config = ConfigDict(frozen=True)

    veh_id: str
    direction: CarAction  # 目標が現在より上のレーンなら CHANGE_LEFT（lane index 増加方向）
    current_lane: int  # 現在レーン（次の1段LCの提供車線 = current_lane + direction step を引くのに使う）
    target_lane: int
    deadline_pos: float  # D
    remaining_k: int  # |目標レーン − 現在レーン|
    current_pos: float  # 縦位置 pos
    wait_time: float  # 活性化からの経過
    # 加速車線で本線へ移る速度まで加速している途中（提供車の割当も車線変更もまだしない。accelerating_to_merge）
    accelerating: bool = False
    # 次に入る車線の前方・締切の手前に障害物がいる（障害物を越えるまで車線を移らない。blocked_by_obstacle）
    blocked: bool = False
    # 自分の車線の前にいる障害物の後端の minGap 手前（前端がそこより先へは行けない）。障害物が無ければ None
    obstacle_end: float | None = None

    @property
    def defers_lane_change(self) -> bool:
        """今は車線を移らない要求か（加速の途中か、障害物の手前）。提供車の割当・車線変更から外す。"""
        return self.accelerating or self.blocked

    @property
    def end_pos(self) -> float:
        """前端が行ける最後の位置: 締切（STAGE_HOLD のときは次の 1 段の締切）か、自分の車線の前の障害物の後端の
        minGap 手前の近い方（回避の締切は障害物の前端なので、障害物の車体の分だけ先になっている）。保持の位置
        （締切の手前で止まって待つ位置）はこの HOLD_END_MARGIN 手前。協調車両の選び方・保持で同じ位置を使う。"""
        end = self.stage_deadline if STAGE_HOLD > 0 else self.deadline_pos
        return end if self.obstacle_end is None else min(end, self.obstacle_end)

    @property
    def stage_deadline(self) -> float:
        """次の 1 段の車線変更の締切（中間の締切）: 締切 D から、このあとに残る車線変更の分 (k − 1)·R を引いた位置。"""
        return self.deadline_pos - (self.remaining_k - 1) * R

    @staticmethod
    def in_activation_window(
        mainlane_edge: str,
        road: str | None,
        target_lane: int | None,
        deadline_pos: float | None,
        lane: int | None,
        lane_pos: float | None,
        request_from: float | None,
    ) -> bool:
        """必須LCの活性化窓内か（早め固定: 操作の要求を出し始める位置 ``request_from`` の通過後、目標車線に未到達）。"""
        if road != mainlane_edge:
            return False
        if target_lane is None or deadline_pos is None or request_from is None or lane is None or lane_pos is None:
            return False
        if lane == target_lane:
            return False
        return lane_pos >= request_from

    @classmethod
    def from_obs(cls, o: VehObs, sim_time: float, mainlane_edge: str) -> "LCRequest | None":
        """観測値から活性な必須LC要求を構成する。障害物・窓外・目標到達済み・必須LCなしなら None。"""
        if o.is_obstacle:
            return None  # 障害物（停止車両）は要求を出さない（操作は締切達成率の母数として残るが調停対象外）
        if not cls.in_activation_window(
            mainlane_edge, o.road, o.target_lane, o.deadline_pos, o.lane, o.lane_pos, o.request_from
        ):
            return None
        # in_activation_window が True の時点で target_lane/deadline_pos/lane/lane_pos は非 None
        if o.target_lane is None or o.deadline_pos is None or o.lane is None or o.lane_pos is None:
            return None
        k = abs(o.target_lane - o.lane)
        direction = CarAction.CHANGE_LEFT if o.target_lane > o.lane else CarAction.CHANGE_RIGHT
        wait_time = sim_time - o.activation_time if o.activation_time is not None else 0.0
        return cls(
            veh_id=o.veh_id,
            direction=direction,
            current_lane=o.lane,
            target_lane=o.target_lane,
            deadline_pos=o.deadline_pos,
            remaining_k=k,
            current_pos=o.lane_pos,
            wait_time=wait_time,
        )

    @staticmethod
    def accelerating_to_merge(req: "LCRequest", speed: float, snap: Snapshot) -> bool:
        """合流ランプから続く車線にいる要求車が、まだ本線へ移る速度まで加速している途中か。

        移る速度は MERGE_SPEED（加速車線の設計到達速度）と、目標車線で最も近い先行車の速度の小さい方（本線のほうが
        遅い渋滞時は、その流れの速さまで加速すれば足りる）。今の速度がこれに届いておらず、MAX_ACCEL で届いてから
        保持と同じ式（``Safety.hold_distance``）で締切の手前に止まれるだけの距離が残っていれば加速の途中とする。
        距離が残っていない（加速車線の終わりが近い）ときは加速の途中とみなさず、今の速度のまま挿入判定だけで移れる
        ようにする（締切に間に合わせる）。
        残りの距離は EDF の鍵と同じく、このあとに残る車線変更の分 (k − 1)·R を引き、保持の位置と同じく HOLD_END_MARGIN を
        引いて測る。
        """
        step = 1 if req.direction == CarAction.CHANGE_LEFT else -1
        merge_speed = MERGE_SPEED
        target_members = snap.lane_members.get(f"{snap.mainlane_edge}_{req.current_lane + step}", [])
        for vid in reversed(target_members):  # 縦位置の昇順
            o = snap.obs[vid]
            if o.lane_pos is not None and o.lane_pos >= req.current_pos:
                merge_speed = min(merge_speed, o.speed)  # 目標車線で最も近い先行車
                break
        if speed >= merge_speed:
            return False
        remaining = (req.deadline_pos - req.current_pos) - (req.remaining_k - 1) * R - HOLD_END_MARGIN
        if Clc.enabled():
            # CLC の式: 加速は CLC_ACCEL、止まる距離は締切の手前の仮の止まった車に IDM で近づくときの望む車間
            return remaining >= (merge_speed**2 - speed**2) / (2 * CLC_ACCEL) + Clc.stop_distance(merge_speed)
        # 保持と同じ式で止まれる距離（Safety.hold_distance。safety が本モジュールを読むので式を直接書く）
        stop = merge_speed * TIME_HEADWAY + merge_speed**2 / (2 * COMFORT_DECEL)
        needed = (merge_speed**2 - speed**2) / (2 * MAX_ACCEL) + stop
        return remaining >= needed

    @classmethod
    def build_all(cls, snap: Snapshot, ramp_lanes: tuple[int, ...] = ()) -> "list[LCRequest]":
        """スナップショット中の全車から、活性な必須LC要求のリストを生成する。

        ramp_lanes（合流ランプから続く車線）にいて、本線へ移る速度まで加速している途中の要求車は ``accelerating`` を立てる。
        次に入る車線の前方・締切の手前に障害物がいる要求車は ``blocked`` を立てる（``blocked_by_obstacle``）。
        """
        obstacles = cls.obstacle_positions(snap)
        requests: list[LCRequest] = []
        for o in snap.obs.values():
            req = cls.from_obs(o, snap.sim_time, snap.mainlane_edge)
            if req is None:
                continue
            if cls.blocked_by_obstacle(req, obstacles):
                req = req.model_copy(update={"blocked": True})
            ahead = [p for p in obstacles.get(req.current_lane, []) if p > req.current_pos]
            if ahead:
                req = req.model_copy(update={"obstacle_end": min(ahead) - VEH_LENGTH - MIN_GAP})
            if req.current_lane in ramp_lanes and cls.accelerating_to_merge(req, o.speed, snap):
                req = req.model_copy(update={"accelerating": True})
            requests.append(req)
        return requests

    @staticmethod
    def obstacle_positions(snap: Snapshot) -> dict[int, list[float]]:
        """本線 edge の車線ごとの障害物（``is_obstacle``。停車に向けて減速している間も含む）の縦位置。"""
        obstacles: dict[int, list[float]] = {}
        for o in snap.obs.values():
            if o.is_obstacle and o.road == snap.mainlane_edge and o.lane is not None and o.lane_pos is not None:
                obstacles.setdefault(o.lane, []).append(o.lane_pos)
        return obstacles

    @staticmethod
    def blocked_by_obstacle(req: "LCRequest", obstacles: dict[int, list[float]]) -> bool:
        """次に入る車線（1 段先）の前方で、締切より手前に障害物がいるか（いれば障害物を越えるまで車線を移らない）。

        入ると障害物の後ろになり、すぐに回避で出ることになる（車線を移ってすぐ戻る動きは現実の車にできない）。
        障害物を越えれば、障害物から締切までのあいだで入る。障害物が締切より先なら妨げにならない。
        要求は出したままにする（``blocked``）。締切前の保持が働き、障害物を越えたあとの残りの距離で止まれる速度で近づく。
        """
        if OBSTACLE_BLOCK >= 2 and req.remaining_k > 1:
            return False  # 途中の車線へは入ってよい（入ったあとは回避の操作で封鎖の手前で目的地の側へ抜ける）
        next_lane = req.current_lane + (1 if req.direction == CarAction.CHANGE_LEFT else -1)
        return any(req.current_pos < p < req.deadline_pos for p in obstacles.get(next_lane, []))
