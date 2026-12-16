"""v2 の車両クラス（自己完結）。

``cav.base_cav`` / ``cav.custom_cav`` からは継承・import しない。縦方向追従（control_speed）と状態観測、
Layer2 の自車挙動・必須LC活性化・障害物化を持つ。Layer1 調停は ``rsu`` が外側で行う。
データ（状態）と振る舞いを1つの pydantic BaseModel にまとめる（``V2Simulation`` と同じ流儀）。
縦方向の追従は相対制動の自前実装（speedMode 0）。速度指令は候補として積み、``apply_speed_command`` が毎 step 1 回だけ出す。
"""

import math
import os
import sys
from typing import TYPE_CHECKING, Any, ClassVar

from pydantic import BaseModel, Field

from status.status import CarStatus
from utils.traci_wrapper import (
    get_lane_max_speed,
    get_sim_time,
    get_veh_acceleration,
    get_veh_best_lane_offsets,
    get_veh_departure,
    get_veh_lane_id,
    get_veh_lane_index,
    get_veh_lane_position,
    get_veh_leader,
    get_veh_pos,
    get_veh_road_id,
    get_veh_route_id,
    get_veh_speed,
    get_veh_type,
)
from v2.constants import (
    ACCEL_JERK,
    COMFORT_DECEL,
    EMERGENCY_DECEL,
    FOLLOW_GAIN,
    FOLLOW_MIN_DECEL,
    FOLLOW_TAU,
    LC_REACTION_LAG,
    LEADER_LOOKAHEAD,
    MAX_ACCEL,
    MAX_DECEL,
    MIN_GAP,
    MOTION_MODEL,
    OBSTACLE_DECEL,
    SUMO_DEFAULT_LC_MODE,
    TIME_STEP,
    YIELD_MIN_SPEED,
)
from v2.layer2.safety import Safety
from v2.lc_request import LCOperation, LCRequest
from v2.speed import RuleTrace, SpeedArbiter, SpeedCandidate
from v2.zone import Zone

if TYPE_CHECKING:
    from simulationStatistics.simulation_statistics import SimulationStatistics

if "SUMO_HOME" in os.environ:
    tools = os.path.join(os.environ["SUMO_HOME"], "tools")
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")
import traci


class V2CAV(BaseModel):
    """1車両の状態（データ）とローカル制御（Layer2 の自車挙動）。Layer1 調停は ``rsu`` が外側で行う。

    生成時（SUMO に add 済みの前提）に ``model_post_init`` で traci から type/route/lane を取得し、SUMO の
    自律車線変更・速度制御を無効化する。静的スカラー優先度（0–7）は持たない（優先度は EDF の鍵で都度決まる）。
    """

    id: str
    type_id: str | None = None
    route: str | None = None  # SUMO ルート（net を通すための経路。機構は参照しない）
    # 必須LC操作（環境が生成時に与える / 障害物エスカレーションで append）。空なら必須LCなし(through)。
    # 未達成(lane!=target)のうち最も deadline が近いものが active_operation（要求を出す対象）。
    operations: list[LCOperation] = Field(default_factory=list)
    # 障害物（突発）: True の車は停止し続け、調停（要求・提供）から除外される。snapshot には載る（安全判定で回避）。
    is_obstacle: bool = False
    # 障害物として停車中の目標位置 [m]（減速して止まるまでの間だけ値を持ち、止まったら None。is_obstacle は減速中から True）
    obstacle_stop_pos: float | None = (
        None  # 停止位置（区間の座標。obstacle_stop_offsets で今の edge の縦位置と比べる）
    )
    obstacle_stop_offsets: dict[str, float] | None = None  # edge → その始端の区間の座標
    # True なら停止位置の手前で止まっても、前が空けば停止位置へ進む（区間の後ろに置く障害物。Obstacle.place）
    obstacle_creep: bool = False
    # 非協調モード（--policy off / off-late）: True なら SUMO 標準制御（LC2013・Krauss）を無効化せず残す。
    # traci からの車線変更・速度指令は一切行わない前提（観測・締切判定の計測だけが動く）。
    sumo_default_control: bool = False
    # 遅通知（--policy off-late）: 必須LC車は活性化窓に入るまで車線変更を凍結し、窓進入時に解禁する。
    # 提案と同じ「締切付き要求が発生してから行動を開始する」情報タイミングに揃えるための制約。
    mlc_notice_at_activation: bool = False
    lc_unlocked: bool = False  # off-late の解禁を一度だけ行うためのフラグ
    # 位置（区間の中では区間の座標: road=区間の名前、lane=区間の車線番号、lane_pos=区間の始まりからの縦位置。v2/zone.py）
    road: str | None = None
    lane_id: str | None = None  # SUMO の車線 ID（区間の中でも SUMO の値。制限速度を引くのに使う）
    lane: int | None = None
    lane_pos: float | None = None
    sumo_road: str | None = None  # SUMO の edge ID（区間の中でも SUMO の値）
    sumo_lane_pos: float | None = None  # SUMO の edge の中の縦位置（区間の中でも SUMO の値）
    zone_lane_offset: int = 0  # 区間の車線番号 − SUMO の車線番号
    zone_lanes_here: int = 0  # 今いる区間の edge の車線数（区間の外とつなぎ目の内部レーンでは 0＝車線変更を命じない）
    pos_x: float | None = None
    pos_y: float | None = None
    speed: float = 0.0
    leader: tuple[str, float] | None = None
    leader_distance: float | None = None
    leader_speed: float | None = None
    leader_accel: float | None = None  # 先行車の直近 step の加速度 [m/s²]（減速中は負）
    relax_leader: str | None = None  # MOTION_MODEL: 車間の緩和を数えている前の車
    relax_start: float = 0.0  # その前の車になった時刻 [s]
    relax_headway0: float = 0.0  # そのときの時間車頭 [s]（ここから TIME_HEADWAY へ戻す）
    length: float = 5.0
    status: CarStatus = CarStatus.NORMAL
    # この step の速度候補（追従 control_speed と Layer2 が積み、apply_speed_command が 1 つに決めて消費する）
    speed_candidates: list[SpeedCandidate] = Field(default_factory=list)
    speed_rule: str | None = None  # 直近 step に採用した規則名（由来ログ・集計用）
    speed_target: float | None = None  # 採用候補の目標速度
    speed_next: float | None = None  # 指令した次 step の速度
    # Layer1 調停の役割（毎Tc フル再構築）。提供車↔要求車の対応を保持する。
    providing_to_id: str | None = None  # 自分が gap を提供している相手（要求車）
    yield_for: str | None = None  # いま譲っている要求車（譲りの継続時間の対象）
    yield_time: float = 0.0  # 同じ要求車に譲り続けている時間 [s]（上限 YIELD_MAX_DURATION）
    yield_cooldown_until: float = 0.0  # この時刻までは提供車に選ばれない
    discretionary_cooldown_until: float = 0.0  # この時刻までは任意の車線変更をしない（Discretionary）
    # 速度利得の積み上げ（Discretionary。左＝車線番号の大きい側）。車線を移ったら 0 に戻すため、積み上げた車線を覚える
    speed_gain_left: float = 0.0
    speed_gain_right: float = 0.0
    speed_gain_lane: tuple[str, int] | None = None
    # 今いる edge の車線ごとの「ルートを続けるのに要る車線変更の数」（getBestLanes の offset の絶対値。edge ごとに取り直す）
    route_lane_offsets: dict[int, int] = Field(default_factory=dict)
    route_lane_offsets_edge: str | None = None
    receiving_from_id: str | None = None  # 自分に gap を提供してくれる相手（提供車）
    sim_time: float = 0.0
    departure_time: float | None = None
    arrival_time: float | None = None
    speed_history: list[float] = Field(default_factory=list)
    emergency_brake_counter: int = 0

    def model_post_init(self, __context: Any) -> None:
        """生成直後（SUMO に車両 add 済み）に traci から属性取得＋SUMO の自律制御を無効化する。

        車線変更は traci.changeLane のみ、速度も traci で管理し、提供車の協調減速など制御介入を可能にする。
        """
        self.type_id = get_veh_type(self.id)
        self.route = get_veh_route_id(self.id)
        self.lane_id = get_veh_lane_id(self.id)
        if not self.sumo_default_control:
            traci.vehicle.setLaneChangeMode(self.id, 0)
            traci.vehicle.setSpeedMode(self.id, 0)
        elif self.mlc_notice_at_activation and self.operations:
            # off-late: 必須LC車は要求（活性化）を知るまで車線変更を凍結。速度は SUMO 標準のまま
            traci.vehicle.setLaneChangeMode(self.id, 0)
        # minGap・tau は車両物理の統一（提案/ベースライン共通、F4）なのでポリシーに依らず揃える
        traci.vehicle.setMinGap(self.id, MIN_GAP)
        traci.vehicle.setTau(self.id, 1.0)

    # --- 時刻記録 ---
    def record_departure_time(self) -> None:
        """出発（投入）時刻を記録する。出発後も snapshot には載るが、出発前は存在しない車両IDである点に注意。"""
        self.departure_time = get_veh_departure(self.id)

    def record_arrival_time(self) -> None:
        """到着（範囲外に出た）時刻を記録する。到着後も snapshot には載るが、以降の観測・制御は行わない。"""
        self.arrival_time = get_sim_time()

    def accumulate_exit_stats(self, stats: "SimulationStatistics", collided: bool) -> None:
        """範囲外に出た自車の走行時間・平均速度・締切達成を統計に加算する（全体のみ。route="" でグループ別には入れない）。"""
        if self.departure_time is not None and self.arrival_time is not None:
            stats.calculate_travel_time("", self.departure_time, self.arrival_time)
        stats.calculate_vehicle_average_speed("", self.speed_history)
        self.record_deadline_outcome(stats, collided)

    def counts_in_deadline_stats(self) -> bool:
        """この車の操作を締切達成の集計と要求・失敗の個票に入れるか。障害物になった車は入れない。

        障害物になった車は要求を出さず（``LCRequest.from_obs``）、調停の対象から外れる。故障や事故で止まった車の
        車線変更は手法が果たすべき要求ではないので、母数からも外す（封鎖を必須LC車に当てる環境で、障害物の車自身の
        要求が未完了として数えられないように）。障害物の計測の操作の個票（``ObstacleMetrics.op_rows``）には
        is_obstacle を付けて残る。
        """
        return not self.is_obstacle

    def record_deadline_outcome(self, stats: "SimulationStatistics", collided: bool) -> None:
        """活性化した必須LC操作について、締切達成（完了数/要求数）を統計へ記録する（F3）。

        spawn 時の必須LC（非回避）と突発障害物の回避操作を別カウンタへ記録する（Bシナリオの達成率）。
        要求数＝活性化した操作（未活性は除く）、完了数＝うち締切位置までに目標レーンへ到達
        （回避は障害物位置を通過）したもの（達成率の分子。2指標分離方式のため衝突は織り込まない）。
        衝突に関与した車の操作数は collided（安全性の参考列）として別掲する。
        stuck で running のまま終わった車は完了せず要求のみ計上＝未完了（incomplete）として現れる
        （テレポート無効方針 §2.4.1 と整合）。出口時とシミュレーション終了時の双方から呼ばれ、
        出口/残存いずれの車も一度だけ計上される。
        障害物になった車の操作は数えない（その車は要求を取り下げ、調停の対象から外れている。``counts_in_deadline_stats``）。
        """
        if not self.counts_in_deadline_stats():
            return
        requested = [op for op in self.operations if not op.is_avoidance and not op.is_return and op.activated]
        if requested:
            completed = sum(1 for op in requested if op.completed_in_time)
            n_collided = len(requested) if collided else 0
            stats.record_deadline_achievement(len(requested), completed, n_collided, len(requested) - completed)
        avoid_requested = [op for op in self.operations if op.is_avoidance and op.activated]
        if avoid_requested:
            avoid_completed = sum(1 for op in avoid_requested if op.completed_in_time)
            n_avoid_collided = len(avoid_requested) if collided else 0
            stats.record_avoidance_achievement(
                len(avoid_requested), avoid_completed, n_avoid_collided, len(avoid_requested) - avoid_completed
            )

    def mandatory_failure_rows(self, env_name: str, collided: bool, phase: str) -> "list[dict[str, Any]]":
        """未完了または衝突関与の活性化済み操作（必須LC・回避）の個票行を返す（該当なしなら空）。

        個票の対象＝(a) 締切内に完了しなかった要求（達成率の失敗）と (b) 衝突関与車の要求
        （完了済みでも安全性の透明性のため記録。completed_in_time_raw 列で完了有無が分かる）。
        回避操作（is_avoidance 列で判別）も同じ分類で記録する（Bシナリオの失敗の透明性）。
        phase: "exit"=範囲外へ退出した時点 / "end"=終了時に running のまま。分類は
        COLLIDED（衝突関与）／TIMEOUT_STUCK（終了時未完了＝立ち往生）／
        EXITED_INCOMPLETE（未完了のまま退出。通常起きない計測異常の検知用）。障害物になった車は出さない。
        """
        if not self.counts_in_deadline_stats():
            return []
        rows: list[dict[str, Any]] = []
        for op in self.operations:
            if not op.activated or op.is_return:
                continue
            if op.completed_in_time and not collided:
                continue
            if collided:
                classification = "COLLIDED"
            elif phase == "end":
                classification = "TIMEOUT_STUCK"
            else:
                classification = "EXITED_INCOMPLETE"
            rows.append(
                {
                    "veh_id": self.id,
                    "env": env_name,
                    "classification": classification,
                    "phase": phase,
                    "route": self.route,
                    "is_avoidance": op.is_avoidance,
                    "target_lane": op.target_lane,
                    "deadline_pos": op.deadline_pos,
                    "activation_time": op.activation_time,
                    "activation_pos": op.activation_pos,
                    "completed_in_time_raw": op.completed_in_time,
                    "collided": collided,
                    "final_road": self.road,
                    "final_lane": self.lane,
                    "final_lane_pos": self.lane_pos,
                    "final_speed": round(self.speed, 2),
                }
            )
        return rows

    # 全要求個票（__requests.csv）の列。空 run でもヘッダを書けるよう writer へ明示的に渡す
    MANDATORY_REQUEST_FIELDS: ClassVar[list[str]] = [
        "veh_id",
        "env",
        "phase",
        "route",
        "target_lane",
        "deadline_pos",
        "activation_time",
        "activation_pos",
        "completion_time",
        "completion_pos",
        "completed_in_time",
        "collided",
        "final_lane",
        "final_lane_pos",
        "hold_time",
        "hold_pos",
        "hold_steps",
        "min_speed",
        "stopped_time",
    ]

    def mandatory_request_rows(self, env_name: str, collided: bool, phase: str) -> "list[dict[str, Any]]":
        """活性化済みの全非回避必須LC操作の個票行を返す（成功要求を含む。完了余裕 margin 評価用）。

        失敗個票（mandatory_failure_rows）と異なり完了した要求も1行ずつ出す。集計側が
        margin = deadline_pos − completion_pos [m]、所要時間 = completion_time − activation_time [s]
        を計算できるよう生値のまま出力する。未完了要求は completion_* が空欄になる。
        締切の手前で待った記録（hold_* / min_speed / stopped_time）は ``record_wait_rule`` と
        ``update_request_speed`` が数えた値。非協調（Layer2 が動かない）では hold_steps は 0。
        障害物になった車は出さない。
        """
        if not self.counts_in_deadline_stats():
            return []
        rows: list[dict[str, Any]] = []
        for op in self.operations:
            if op.is_avoidance or op.is_return or not op.activated:
                continue
            if op.completed_in_time and (op.completion_time is None or op.completion_pos is None):
                raise ValueError(
                    f"完了済み必須LC操作に完了時刻/位置が記録されていません: veh={self.id} "
                    f"target_lane={op.target_lane} deadline_pos={op.deadline_pos}"
                )
            rows.append(
                {
                    "veh_id": self.id,
                    "env": env_name,
                    "phase": phase,
                    "route": self.route,
                    "target_lane": op.target_lane,
                    "deadline_pos": op.deadline_pos,
                    "activation_time": op.activation_time,
                    "activation_pos": op.activation_pos,
                    "completion_time": op.completion_time,
                    "completion_pos": op.completion_pos,
                    "completed_in_time": op.completed_in_time,
                    "collided": collided,
                    "final_lane": self.lane,
                    "final_lane_pos": self.lane_pos,
                    "hold_time": op.hold_time,
                    "hold_pos": op.hold_pos,
                    "hold_steps": op.hold_steps,
                    "min_speed": op.min_speed,
                    "stopped_time": round(op.stopped_time, 6),  # 0.1 s の足し算の丸め誤差を落とす
                }
            )
        return rows

    # 回避の要求の個票（__avoid_requests.csv）の列。障害物のある run では空でもヘッダを書く
    AVOIDANCE_REQUEST_FIELDS: ClassVar[list[str]] = [
        "veh_id",
        "env",
        "phase",
        "route",
        "blocked_lane",
        "target_lane",
        "deadline_pos",
        "beyond_section",
        "activation_time",
        "activation_pos",
        "leave_time",
        "leave_pos",
        "completion_time",
        "completion_pos",
        "completed_in_time",
        "collided",
        "final_lane",
        "final_lane_pos",
        "leave_min_speed",
        "min_speed",
        "stopped_time",
    ]

    def avoidance_request_rows(self, env_name: str, collided: bool, phase: str) -> "list[dict[str, Any]]":
        """活性化済みの回避の操作の個票行を返す（完了した要求を含む。記録だけ）。

        completion_* は障害物の位置を通過した時刻と縦位置（区間の後ろの障害物は避ける車線に着いた時刻と縦位置）、
        leave_* は障害物の手前で障害物の車線を初めて出た時刻と縦位置。min_speed・stopped_time は活性化から完了まで、
        leave_min_speed は活性化から障害物の車線を出るまでの値。未完了・未退出は空欄。障害物になった車は出さない。
        """
        if not self.counts_in_deadline_stats():
            return []
        return [
            {
                "veh_id": self.id,
                "env": env_name,
                "phase": phase,
                "route": self.route,
                "blocked_lane": op.blocked_lane,
                "target_lane": op.target_lane,
                "deadline_pos": op.deadline_pos,
                "beyond_section": op.beyond_section,
                "activation_time": op.activation_time,
                "activation_pos": op.activation_pos,
                "leave_time": op.leave_time,
                "leave_pos": op.leave_pos,
                "completion_time": op.completion_time,
                "completion_pos": op.completion_pos,
                "completed_in_time": op.completed_in_time,
                "collided": collided,
                "final_lane": self.lane,
                "final_lane_pos": self.lane_pos,
                "leave_min_speed": op.leave_min_speed,
                "min_speed": op.min_speed,
                "stopped_time": round(op.stopped_time, 6),  # 0.1 s の足し算の丸め誤差を落とす
            }
            for op in self.operations
            if op.is_avoidance and op.activated
        ]

    def update_request_speed(self) -> None:
        """活性化済みで未完了の操作に、この step の速度で最低速度・1 m/s 未満だった時間を更新する（要求個票の min_speed・stopped_time。全ポリシー共通）。"""
        for op in self.operations:
            if not op.activated or op.completed_in_time or op.is_return:
                continue
            if op.min_speed is None or self.speed < op.min_speed:
                op.min_speed = self.speed
            if self.speed < YIELD_MIN_SPEED:
                op.stopped_time += TIME_STEP
            if op.is_avoidance and op.leave_time is None:
                if op.leave_min_speed is None or self.speed < op.leave_min_speed:
                    op.leave_min_speed = self.speed

    def record_wait_rule(self, rule: str) -> None:
        """この step に採用した速度の規則が保持なら、要求を出している操作に数える（要求個票の hold_*）。

        要求を出している操作は ``active_operation``（Snapshot が要求を作るときと同じ選び方）。
        """
        if rule != "hold":
            return
        op = self.active_operation()
        if op is None:
            return
        if op.hold_time is None:
            op.hold_time, op.hold_pos = self.sim_time, self.lane_pos
        op.hold_steps += 1

    def route_lane_offsets_here(self) -> dict[int, int]:
        """区間の車線ごとの「ルートを続けるのに要る車線変更の数」（getBestLanes）。同じ SUMO の edge にいるあいだは
        最初に取った値を使う。

        getBestLanes は今いる edge の SUMO の車線番号で返すので、区間の車線番号に直して覚える（edge 1 本の区間では同じ値）。
        """
        if self.route_lane_offsets_edge != self.sumo_road:
            offset = self.zone_lane_offset
            self.route_lane_offsets = {lane + offset: n for lane, n in get_veh_best_lane_offsets(self.id).items()}
            self.route_lane_offsets_edge = self.sumo_road
        return self.route_lane_offsets

    def off_route_without_operation(self, edge: str) -> bool:
        """本線 edge で、待っている操作を持たずに、ルートへ続かない車線（加速車線・出口へ抜ける補助車線など）にいるか。

        現実性の検査（``StrandedVehicles``）が数えるだけで、挙動は変えない。障害物（停止車両）は数えない。
        """
        if self.is_obstacle or self.road != edge or self.lane is None:
            return False
        if self.zone_lanes_here == 0:
            return False  # edge のつなぎ目の内部レーン（getBestLanes の車線番号を区間に直せない）
        if self.active_operation() is not None:
            return False  # 待っている操作がある（その操作が車線を決める）
        return self.route_lane_offsets_here().get(self.lane, 0) > 0

    def active_operation(self) -> LCOperation | None:
        """未完了（is_done が False）の操作のうち、最も deadline が近いものを返す（なければ None）。

        締切が同じなら回避操作を先にする（区間の後ろの障害物の回避は締切が区間の終端で、元の操作と同じになりうる。
        回避で目標レーンを離れた車が元の目標レーンへ戻ろうとしないように）。
        """
        pending = [op for op in self.operations if not op.is_done(self.lane, self.lane_pos)]
        if not pending:
            return None
        return min(pending, key=lambda op: (op.deadline_pos, not op.is_avoidance))

    def update_activation(self, mainlane_edge: str) -> None:
        """各未達成操作が活性化窓に初めて入った時刻を記録する（早め固定活性化、操作ごとに一度だけ）。

        off-late（遅通知の非協調）はここが「要求を知る」瞬間: 凍結していた車線変更を SUMO 標準
        （LC2013 の既定モード）へ解禁し、以降の完遂は LC2013 に委ねる。
        要求を出し始める位置は操作ごとの ``request_from``（off-late の解禁位置も連動する）。
        """
        for op in self.operations:
            if op.activated:
                continue
            if LCRequest.in_activation_window(
                mainlane_edge, self.road, op.target_lane, op.deadline_pos, self.lane, self.lane_pos, op.request_from
            ):
                op.activated = True
                op.activation_time = self.sim_time
                op.activation_pos = self.lane_pos
            elif op.attached_in_window_time is not None:
                # 窓の中で付いた回避の操作で、付けたその step のうちに移り終えたもの（記録は付けたときの時刻と位置）
                op.activated = True
                op.activation_time = op.attached_in_window_time
                op.activation_pos = op.attached_in_window_pos
        if self.mlc_notice_at_activation and not self.lc_unlocked and any(op.activated for op in self.operations):
            traci.vehicle.setLaneChangeMode(self.id, SUMO_DEFAULT_LC_MODE)
            self.lc_unlocked = True

    def update_deadline_achievement(self, mainlane_edge: str) -> None:
        """締切位置までに目標へ到達した操作を一度だけ記録する（締切達成率 F3 の分子判定）。

        非回避＝締切位置までに目標レーンへ到達（``reached_target_in_time``）。
        回避＝障害物位置（=締切）の通過（``is_done``。障害物がレーンを塞ぐため通過＝回避完了）。
        本線上でのみ判定する（本線外は lane index が別 edge のもので target_lane と比較できない）。
        v2 の車線変更は活性化済み要求への調停実行（Layer2）でしか起きないため、到達は本線上で確定する。
        """
        if self.road != mainlane_edge:
            return
        for op in self.operations:
            if op.completed_in_time or op.is_return or not op.activated:
                continue  # 要求を出し始める前の操作（区間の手前の本線など）は、まだ数えない
            if op.is_avoidance:
                # 障害物の手前で障害物の車線を初めて出た時刻と縦位置（回避の要求の個票用。記録だけ）
                if (
                    op.leave_time is None
                    and op.blocked_lane is not None
                    and self.lane != op.blocked_lane
                    and self.lane_pos is not None
                    and self.lane_pos < op.deadline_pos
                ):
                    op.leave_time = self.sim_time
                    op.leave_pos = self.lane_pos
                # 区間の後ろの障害物は区間の中で通過を見られないので、避ける車線に着いたら達成とする
                if op.is_done(self.lane, self.lane_pos) or (op.beyond_section and self.lane == op.target_lane):
                    op.completed_in_time = True
                    op.completion_time = self.sim_time  # 回避の要求の個票用（記録だけ）
                    op.completion_pos = self.lane_pos
            elif op.reached_target_in_time(self.lane, self.lane_pos):
                op.completed_in_time = True
                op.completion_time = self.sim_time
                op.completion_pos = self.lane_pos

    def start_obstacle_stop(self, stop_pos: float, offsets: dict[str, float], creep: bool = False) -> None:
        """この車を障害物にするため、stop_pos で止まるよう減速を始める（調停から外し、車線変更を止める）。

        減速は毎 step、提案の車は ``control_speed`` の候補（規則 stopping）として、非協調の車は
        ``Obstacle.place`` から ``brake_as_obstacle`` で入れる。止まったら ``make_obstacle`` で停止を固定する。
        """
        self.is_obstacle = True
        self.obstacle_stop_pos = stop_pos
        self.obstacle_stop_offsets = offsets
        self.obstacle_creep = creep
        traci.vehicle.setLaneChangeMode(self.id, 0)

    def obstacle_brake_decel(self) -> float:
        """停車中の障害物が目標位置で止まる減速度（OBSTACLE_DECEL 以上、|MAX_DECEL| 以下。位置を越えていれば最大）。"""
        remaining = self.obstacle_remaining()
        if remaining is None:
            return abs(MAX_DECEL)
        if remaining <= 0:
            return abs(MAX_DECEL)
        return min(abs(MAX_DECEL), max(OBSTACLE_DECEL, self.speed**2 / (2 * remaining)))

    def obstacle_remaining(self) -> float | None:
        """停止位置までの残りの距離 [m]（区間の座標で比べる。今の edge が座標に無ければ None）。"""
        if self.obstacle_stop_pos is None or self.lane_pos is None or self.obstacle_stop_offsets is None:
            return None
        off = self.obstacle_stop_offsets.get(self.road) if self.road is not None else None
        if off is None:
            return None
        return self.obstacle_stop_pos - (off + self.lane_pos)

    def brake_as_obstacle(self) -> None:
        """停車中の障害物の速度を 1 step 分下げる（非協調の車用。提案の車は control_speed の候補が同じ減速を入れる）。"""
        traci.vehicle.setSpeed(self.id, max(0.0, self.speed - self.obstacle_brake_decel() * TIME_STEP))

    def make_obstacle(self) -> None:
        """停車し終えたこの車を障害物（突発）として固定する。停止し、is_obstacle で調停（要求・提供）から外れる。

        操作リストは捨てない（締切達成率 F3 の母数のため保持）。本来の必須LCが活性化済みのまま障害物化
        された車は、停止して目標へ到達できず終了時に未完了＝失敗として計上される（テレポート無効方針 §2.4.1）。
        要求生成側 ``LCRequest.from_obs`` が is_obstacle を除外するため、操作を残しても障害物が要求を出すことはない。

        非協調ポリシー（SUMO 標準制御が生きている車）でも障害物という摂動を提案と同一にするため、
        速度モード・車線変更を明示的に無効化してから停止させる: 既定 speedMode のままでは緩減速で
        指定位置より先に止まり、LC2013 が生きていると停止車が自力で車線変更して封鎖が解けてしまう。
        edf/none では生成時に設定済みの値の再設定（冪等・挙動不変）。
        """
        self.is_obstacle = True
        self.obstacle_stop_pos = None
        self.obstacle_stop_offsets = None
        self.obstacle_creep = False
        traci.vehicle.setSpeedMode(self.id, 0)
        traci.vehicle.setLaneChangeMode(self.id, 0)
        traci.vehicle.setSpeed(self.id, 0.0)

    # --- 状態観測 ---
    def update_self_observation(self, zone: Zone) -> None:
        """毎step、自車の観測値を traci から取得して自身を更新する。区間の中の位置は区間の座標に直す（v2/zone.py）。"""
        self.sim_time = get_sim_time()
        pos = get_veh_pos(self.id)
        self.pos_x, self.pos_y = pos[0], pos[1]
        lane_pos = get_veh_lane_position(self.id)
        self.speed = get_veh_speed(self.id)
        self.speed_history.append(self.speed)
        road = get_veh_road_id(self.id)
        lane = get_veh_lane_index(self.id)
        self.lane_id = get_veh_lane_id(self.id)
        self.sumo_road = road
        self.sumo_lane_pos = lane_pos
        located = zone.locate(road, lane, lane_pos, self.lane_id)
        if located is None:
            self.road, self.lane, self.lane_pos = road, lane, lane_pos
            self.zone_lane_offset, self.zone_lanes_here = 0, 0
        else:
            self.road, self.lane, self.lane_pos = zone.name, located.lane, located.pos
            self.zone_lane_offset, self.zone_lanes_here = located.lane_offset, located.lanes_here
        # 前の車を探す距離（MOTION_MODEL では最高速度から式で決まる。Safety.leader_lookahead）
        lookahead = Safety.leader_lookahead() if MOTION_MODEL > 0 else LEADER_LOOKAHEAD
        self.leader = get_veh_leader(self.id, lookahead)
        self.leader_distance = self.leader[1] if self.leader is not None else None
        self.leader_speed = get_veh_speed(self.leader[0]) if self.leader is not None else None
        self.leader_accel = get_veh_acceleration(self.leader[0]) if self.leader is not None else None
        self.speed_candidates.clear()

    def sumo_lane_for(self, zone_lane: int) -> int | None:
        """区間の車線 ``zone_lane`` の、今いる edge での SUMO の車線番号（changeLane に渡す値）。

        区間の外・つなぎ目の内部レーンにいるとき、今の edge にその車線が無いときは None（車線変更を命じない）。
        """
        lane = zone_lane - self.zone_lane_offset
        return lane if 0 <= lane < self.zone_lanes_here else None

    # --- 縦方向制御（car-following）: 候補を出すだけ。指令は apply_speed_command が 1 回だけ出す ---
    def propose(self, rule: str, target: float, decel: float, accel: float = MAX_ACCEL, tag: str = "") -> None:
        """この step の速度候補を 1 つ足す（規則名・目標速度・そこへ向かうときに許す減速度／加速度・分かれ道の印）。"""
        self.speed_candidates.append(SpeedCandidate(rule=rule, target=target, decel=decel, accel=accel, tag=tag))

    def control_speed(self) -> None:
        """前方車両との車間に応じた追従の候補（緊急・臨界・追従・制限速度）を出す。SUMO の安全制御は無効化済み。

        安全車間は ``max(Safety.net_required(自車速, 前車速), 自車速·FOLLOW_TAU)``（相対制動の必要量と時間車頭 1.0 s の
        大きい方）で、minGap 控除済みの ``leader_distance`` と比べる（バンパー間ではこれに minGap を足した車間になる。
        挿入判定・SUMO の Krauss と同じ数え方）。車間の過不足に比例して前車速度の
        前後に目標を取る線形則（目標 = 前車速度 + FOLLOW_GAIN·(車間 − 安全車間)）。前車より速いときは、必要な分だけの
        減速度（``_closing_decel``。前車が今の減速を続けると見込む）で目標へ下げる（車間が安全車間を割っていれば目標は
        前車速度以下）。遅いか同速で車間が不足していれば FOLLOW_MIN_DECEL 以下で緩く下げて車間を戻す（前車が減速して
        いれば、安全車間より速く車間が縮まない減速度までは下げる）。余裕があれば余剰に比例して詰める。
        役割（YIELDING / LANE_CHANGING）による加速禁止は無い: 譲り・整列・保持が要るときは Layer2 が候補を足し、
        調停で最も遅い候補が勝つ。
        """
        if self.is_obstacle:
            if self.obstacle_stop_pos is None:
                traci.vehicle.setSpeed(self.id, 0.0)  # 停車し終えた障害物は止まり続ける（速度調停の対象外）
                return
            # 停車中: 目標位置で止まる減速を候補に足し、追従の候補と調停する（前が詰まれば追従が勝つ）。
            # creep なら目標を「目標位置で OBSTACLE_DECEL で止まれる速度」にし、手前で止まっても前が空けば進む
            target = 0.0
            remaining = self.obstacle_remaining()
            if self.obstacle_creep and remaining is not None and remaining > 0:
                target = math.sqrt(2 * OBSTACLE_DECEL * remaining)
            self.propose("stopping", target, self.obstacle_brake_decel())
        if self.lane_id is None:
            return
        speed_limit = get_lane_max_speed(self.lane_id)
        self.propose("limit", speed_limit, abs(MAX_DECEL))
        if self.leader is None or self.leader_speed is None or self.leader_distance is None:
            self.relax_leader = None
            return
        gap, v, v_lead = self.leader_distance, self.speed, self.leader_speed
        speed_diff = v - v_lead
        if speed_diff > 0:
            # 緊急制動（最後の砦）: 前車速度へ揃える前にバンパー間が minGap を割る（控除済み距離が 0 を切る）とき、
            # 最大減速 |MAX_DECEL| で足りなければ EMERGENCY_DECEL までの減速を許す。発動回数は結果に出力する。
            room = gap - speed_diff * TIME_STEP  # 1 step 後の控除済み距離
            needed = speed_diff**2 / (2 * room) if room > 0 else math.inf
            if needed > abs(MAX_DECEL):
                self.emergency_brake_counter += 1
                self.propose(SpeedArbiter.EMERGENCY, v_lead, min(needed, EMERGENCY_DECEL))
                return
        if MOTION_MODEL > 0:
            # ふだんの車間（時間車頭・快適な減速まで）と、安全に要る速度（反応の遅れ・最大減速まで）の 2 つ
            if self.leader[0] != self.relax_leader:  # 前の車が替わった: そのときの時間車頭から戻し始める
                self.relax_leader, self.relax_start = self.leader[0], self.sim_time
                self.relax_headway0 = Safety.relax_start_headway(gap, v)
            headway = Safety.relaxed_headway(self.relax_headway0, self.sim_time - self.relax_start)
            self.propose("follow", min(speed_limit, Safety.comfort_speed(gap, v_lead, headway)), COMFORT_DECEL)
            self.propose("safe", min(speed_limit, Safety.reaction_safe_speed(gap, v_lead)), abs(MAX_DECEL))
            return
        if speed_diff > 0:
            # 臨界制動バンド: 相対制動に必要な距離（＋固定 1 m ＋ 離散制御ラグ 0.2 s 分）を割り込んだら最大減速で前車速度へ
            braking_needed = (v**2 - v_lead**2) / (2 * abs(MAX_DECEL)) + 1.0 + 0.2 * v
            if gap < braking_needed:
                self.propose("critical", v_lead, abs(MAX_DECEL))
                return
        safety_gap = max(Safety.net_required(v, v_lead), v * FOLLOW_TAU)  # minGap 控除済みの車間に対する安全車間
        target = max(0.0, min(speed_limit, v_lead + FOLLOW_GAIN * (gap - safety_gap)))
        lead_brake = max(0.0, -(self.leader_accel or 0.0))  # 前車の今の減速度（加速中・一定なら 0）
        below_safety = gap < safety_gap
        if speed_diff > 0:
            # 前車より速い: 必要な分だけ減速する（以前は車間に余裕があるときほど最大減速で目標へ向かっていた）
            decel = self._closing_decel(v, v_lead, gap, below_safety, lead_brake)
            self.propose("follow", min(target, v_lead) if below_safety else target, decel)
        elif not below_safety:
            self.propose("follow", target, abs(MAX_DECEL))
        else:
            # 前車より遅い／同速で車間が不足: 緩く下げて車間を戻す（前車が減速していれば、それに遅れない減速度まで）
            decel = max(FOLLOW_MIN_DECEL, self._keep_safety_decel(v, v_lead, lead_brake))
            self.propose("follow", target, min(decel, abs(MAX_DECEL)))

    def apply_speed_command(self) -> str:
        """この step の候補から次 step の速度を 1 つ決めて setSpeed し、採用した規則名を返す（候補は消費する）。

        加速度は、前 step の加速度（減速中なら 0）から ACCEL_JERK·Δt までしか上げない（アクセルの踏み込みの速さの上限。
        ブレーキ側は制限しない）。障害物は control_speed で停止固定済み。候補が無い（走行レーン未確定など）ときは指令を出さない。
        """
        if self.is_obstacle and self.obstacle_stop_pos is None:
            self.speed_candidates.clear()
            return "obstacle"
        if not self.speed_candidates:
            self.speed_rule = None
            return "none"
        next_speed, chosen = SpeedArbiter.choose(self.speed, self.speed_candidates)
        RuleTrace.hit(f"speed:{chosen.rule}:{chosen.tag}" if chosen.tag else f"speed:{chosen.rule}")
        next_speed = min(next_speed, self.speed + self._accel_cap() * TIME_STEP)
        traci.vehicle.setSpeed(self.id, next_speed)
        self.speed_rule, self.speed_target, self.speed_next = chosen.rule, chosen.target, next_speed
        self.speed_candidates.clear()
        return chosen.rule

    # --- 計算ヘルパ ---
    def _accel_cap(self) -> float:
        """この step に許す加速度の上限: 前 step の加速度（減速中なら 0）＋ ACCEL_JERK·Δt（MAX_ACCEL まで）。"""
        if MOTION_MODEL > 0:
            return MAX_ACCEL  # 加速の側の上げ方の上限は使わない
        a_prev = (self.speed_history[-1] - self.speed_history[-2]) / TIME_STEP if len(self.speed_history) >= 2 else 0.0
        return min(MAX_ACCEL, max(a_prev, 0.0) + ACCEL_JERK * TIME_STEP)

    @staticmethod
    def _closing_decel(v: float, v_lead: float, net_gap: float, below_safety: bool, lead_brake: float) -> float:
        """前車より速いときに前車の速度へ揃える減速度（前車が今の減速 lead_brake を続けると見込んで、必要な分だけ）。

        基本は、前車と同じ速度になったときに同速の安全車間 s_eq ＝ max(net_required(v前, v前), v前·FOLLOW_TAU) が
        残る相対の減速度 Δv²/(2·(車間 − s_eq)) に前車の減速度を足したもの。車間がそれに足りないときは、バンパー間が
        minGap になるまでの残り（minGap 控除済みの車間）の半分で揃う相対の減速度 Δv²/車間 を使う（両者は車間 2·s_eq で
        つながる）。
        車間が安全車間を割っているときは ``_keep_safety_decel`` も下回らない（臨界の帯へ入らないため）。
        FOLLOW_MIN_DECEL〜|MAX_DECEL| に収める。
        """
        speed_diff = v - v_lead
        s_eq = max(Safety.net_required(v_lead, v_lead), v_lead * FOLLOW_TAU)
        room = max(net_gap - s_eq, net_gap / 2)
        needed = (speed_diff**2 / (2 * room) if room > 0 else abs(MAX_DECEL)) + lead_brake
        if below_safety:
            needed = max(needed, V2CAV._keep_safety_decel(v, v_lead, lead_brake))
        return min(max(needed, FOLLOW_MIN_DECEL), abs(MAX_DECEL))

    @staticmethod
    def _keep_safety_decel(v: float, v_lead: float, lead_brake: float) -> float:
        """安全車間（相対制動の必要量 net_required(v, v前)）より速く車間が縮まない減速度。

        車間は Δv で縮み、net_required は自車の減速で (v/|MAX_DECEL| ＋ LC_REACTION_LAG)·b、前車の減速で
        (v前/|MAX_DECEL|)·lead_brake だけ変わるので、b ≥ (Δv ＋ v前·lead_brake/|MAX_DECEL|) / (v/|MAX_DECEL| ＋ LC_REACTION_LAG)。
        """
        if v <= 0:
            return 0.0
        return (v - v_lead + v_lead * lead_brake / abs(MAX_DECEL)) / (v / abs(MAX_DECEL) + LC_REACTION_LAG)
