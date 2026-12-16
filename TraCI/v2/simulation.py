"""v2 のシミュレーション（状態保持＋実行）と毎step メインループ（2フェーズの骨格）。

``V2Simulation`` が1回のシミュレーションの状態保持と実行（run）・流入・到着処理・統計配線を担う。
調停（Layer1=RSU/EDF）・実行（Layer2）・観測（V2CAV）・障害物（Obstacle）は各クラスのメソッドに委譲する。
``custom.py`` の run() を踏襲しつつ V2CAV を用い、タイムスペース図(matplotlib)出力は省略する。
"""

from datetime import datetime
import os
import random
import sys
import time
from typing import Any, NamedTuple

from pydantic import BaseModel, Field

from simulationStatistics.simulation_statistics import SimulationStatistics
from utils.traci_wrapper import (
    get_colliding_veh_id_list,
    get_edge_lane_number,
    get_sim_arrived_veh_id_list,
    get_sim_departed_veh_id_list,
    get_sim_time,
    get_veh_id_list,
)
from v2.arbitration_timing import ArbitrationTiming
from v2.constants import (
    ACTIVATION_MARGIN,
    DRAIN_MAX,
    LC_REVERSAL_WINDOW,
    TC,
    TIME_STEP,
)
from v2.comm import CommLayer
from v2.cosim import Ns3Link
from v2.environment import Environment, Group
from v2.feasibility import (
    ChainedLaneChanges,
    Feasibility,
    LanePositions,
    LaneChangeReversals,
    MinGapViolations,
    StrandedVehicles,
)
from v2.layer1.priority import EDF, FCFS, Key, KeyedRequest
from v2.layer1.rsu import RSU, Assignment
from v2.layer2.discretionary import Discretionary, DiscretionaryCounts
from v2.layer2.pair_executor import Layer2
from v2.layer2.safety import Safety
from v2.lc_request import LCOperation, LCRequest
from v2.obstacle import LaneContinuation, Obstacle
from v2.obstacle_metrics import ObstacleMetrics
from v2.policy import Policy
from v2.snapshot import Snapshot
from v2.speed import RuleTrace, SpeedLog
from v2.v2_cav import V2CAV
from v2.zone import Zone

if "SUMO_HOME" in os.environ:
    tools = os.path.join(os.environ["SUMO_HOME"], "tools")
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")
import traci

OUTPUT_DIR = "simulationStatistics/statistics/v2"


class GroupDepartTimes(NamedTuple):
    """グループと、その流入時刻リストのペア（seed で決まる投入スケジュール）。``for group, times in ...`` 展開可。"""

    group: Group
    times: list[float]  # 投入時刻 [s] の昇順リスト


class CollisionEvent(NamedTuple):
    """衝突イベント（検出時刻と巻き込まれた車両ID群）。``for time, vehicle_ids in ...`` 展開可。"""

    time: float
    vehicle_ids: list[str]


class V2Simulation(BaseModel):
    """1回のシミュレーションの状態保持と実行（run）・流入・到着処理を担う。

    可変フィールドは pydantic の default_factory でインスタンスごとに生成され共有されない。
    heavily mutated なので frozen にしない（fields は V2CAV/Environment 等すべて pydantic ネイティブ）。
    """

    simulation_time: float
    env: Environment
    total_inflow: float  # 総流入量 Q [veh/h]
    mlc_ratio: float  # 必須LC車の比率 f（0..1）
    seed: str  # 乱数シード（統計ラベル用。random.seed の実行はエントリ側）
    obstacle: Obstacle | None = None  # 突発障害物（指定レーン・位置・時刻）。None なら障害物なし
    policy: Policy = Policy.EDF  # 調停ポリシー（アブレーション比較の切替軸。柱B）
    # 活性化窓 [m]（締切Dの何m手前から要求を活性化するか）。None なら環境の既定（合流・織り込みは区間に入った時点、
    # 分流・封鎖は ACTIVATION_MARGIN）。柱B-2 の猶予距離比較でのみ値を指定する。off-late の車線変更解禁位置も本値に連動する
    activation_margin: float | None = None

    veh_id: int = 0  # 次に投入する車両へ振る連番ID
    # グループ別の流入時刻（環境のグループ定義順を保持）
    group_depart_times: list[GroupDepartTimes] = Field(default_factory=list)
    inflow_through: int = 0  # CSV 用: 必須LCなし車の流入量
    inflow_mlc: int = 0  # CSV 用: 必須LC車の流入量
    vehicles: list[V2CAV] = Field(default_factory=list)
    total_departed: list[str] = Field(default_factory=list)
    exit_vehicles: list[str] = Field(default_factory=list)
    canceled_vehicles: list[str] = Field(default_factory=list)
    collision_history: list[CollisionEvent] = Field(default_factory=list)
    collided_ids: set[str] = Field(default_factory=set)  # 衝突に一度でも関与した車両ID（達成率の未達成判定に使う）
    emergency_brake_total: int = 0  # 緊急制動（|MAX_DECEL| 超の減速）の発動回数の合計（退出車＋終了時の残車）
    speed_rule_counts: dict[str, int] = Field(default_factory=dict)  # 速度指令で採用した規則名 → 車両・step 数
    # 各車線の待ち行列（流入レーン選択の負荷分散に使う）。レーンは環境により可変なので動的に作る
    lane_queues: dict[str, list[str]] = Field(default_factory=dict)  # 投入レーン（"<edge>_<レーン>"）ごとの未発進の車
    zone: Zone | None = None  # 調停区間（run の始めに道路網から作る。v2/zone.py）

    def run(self, stats: SimulationStatistics, link: Ns3Link | None = None) -> None:
        """1 run を最後まで回す。``link`` を渡すと，通信の受信を ns-3 との閉ループ連携で決める（v2/cosim.py）。"""
        zone = Zone.build(self.env)  # 区間の長さを環境の定義と照合する
        self.zone = zone
        Safety.set_max_speed(zone.max_speed)  # 最高速度は道路の制限速度から（締切の手前の範囲などの式が使う）
        self._set_environment(zone)
        if self.obstacle is not None and not zone.is_single_edge:
            raise ValueError(
                f"突発障害物は、区間（手前の本線を除く）が edge 1 本の環境でだけ使えます（環境 {self.env.name} の区間は "
                f"{len(zone.spans)} 本の edge: {', '.join(s.edge for s in zone.spans)}）"
            )
        # 突発障害物。発生後、本線レーン数はエスカレーションの回避先選択に使う
        obstacle_num_lanes = zone.lane_count if self.obstacle is not None else 0
        obstacle_request_from = (
            0.0  # 回避の要求を出し始める縦位置（障害物の指定位置のマージン手前。Obstacle.request_from）
        )
        obstacle_placed_pos: float | None = None
        obstacle_target_id: str | None = None  # 位置到達トリガで pos 手前から監視中の車（pos 到達で停止＝障害物化）
        # 区間の終端より先に置く障害物は、障害物のレーンが終端で続く次の edge の車線の上に置く
        obstacle_cont: LaneContinuation | None = None
        if self.obstacle is not None:
            if self.obstacle.beyond(self.env.mainlane_length):
                obstacle_cont = LaneContinuation.of(self.env.mainlane_edge, self.obstacle.lane)
            self.obstacle.validate_for(
                self.env.mainlane_edge, obstacle_num_lanes, self.env.mainlane_length, obstacle_cont
            )
            obstacle_request_from = self.obstacle.request_from(self.avoidance_margin(), zone)
        # 柱B-2: 障害物 run の方式間比較指標（観測のみ・挙動不変。sidecar CSV へ出力）
        obstacle_metrics = (
            ObstacleMetrics(
                appear_time=self.obstacle.appear_time, obstacle_lane=self.obstacle.lane, target_pos=self.obstacle.pos
            )
            if self.obstacle is not None
            else None
        )

        running_list: list[str] = []
        tc_accumulator = 0.0
        mandatory_failures: list[dict[str, Any]] = []  # 新定義で未達成となった必須LC要求の個票（run 終了時に CSV へ）
        mandatory_requests: list[dict[str, Any]] = []  # 全必須LC要求の個票（成功含む。完了余裕 margin 評価用）
        avoidance_requests: list[dict[str, Any]] = []  # 回避の要求の個票（成功含む。障害物のある run だけ書く）
        inflow_closed = False  # simulation_time 到達時に一度だけ未発進車を除去（ドレーン開始）
        last_request_log_sec = -1
        tie_events = 0  # Phase A の鍵に同点が出た Tc ラウンド数（デッドロックフリーなら 0）
        double_assign_events = 0  # 同一提供車が二重割当された Tc ラウンド数（横取り禁止なら 0）
        total_lc = 0  # Layer2 で実行された瞬時LCの総数
        snap: Snapshot | None = None  # 今 step の車側の実測（各車が知る自分の状態。Layer2 の入力）
        assignments: list[Assignment] = []  # 路側機の直近 Tc の割当（検査・ログ用）
        believed: list[Assignment] = []  # 提供車が受け取っている割当（Layer2 の入力。理想通信では assignments と同じ）
        req_by_id: dict[str, LCRequest] = {}  # 今 step の各車の要求（id 引き。調停ポリシーの順）
        req_keys: dict[str, Key] = {}  # 各要求車が自分の要求から計算した調停の鍵（協調メッセージに載せる）
        # 上り・下り・車車間の通信（既定は理想通信＝遅延 0・ロス 0。ns-3 連携では ns-3 の受信で届く）
        comm = CommLayer.from_constants(self.seed) if link is None else CommLayer.external(self.seed)
        RuleTrace.reset()
        speed_log = SpeedLog.from_env()  # V2_SPEED_LOG=<path> のときだけ全車の速度指令を記録する
        prev_lanes: LanePositions = {}  # 前 step の本線上の (車線, 縦位置)。現実性の検査に使う
        overlap_lc = 0  # 車体が重なる位置への車線変更の数（0 であるべき）
        crossing_lc = 0  # 横に重なった 2 台が互いの車線へ移ったすり抜けの数（0 であるべき）
        reversals = LaneChangeReversals()  # 車線を移ってすぐ元の車線へ戻った数（0 であるべき）
        chained = ChainedLaneChanges()  # 車線を移ってすぐ、もう 1 回車線を移った数（次の step・先へ。観測のみ）
        stranded = StrandedVehicles()  # 操作を持たずにルートへ続かない車線にいた車の数（0 であるべき）
        min_gap = MinGapViolations()  # 前の車との車間が最小車間距離を割った回数（衝突は車体が重なったときだけ）
        discretionary = DiscretionaryCounts()  # 任意の車線変更の回数と、条件 4・5 で止めた回数
        arbitration_timing = ArbitrationTiming()  # 調停 1 周期ごとの計算時間（壁時計。調停の結果は変えない）

        while self._should_continue():
            traci.simulationStep()
            self._check_collision()

            arrived_list = get_sim_arrived_veh_id_list()  # 直近stepで範囲外に出た（到着した）車両ID
            departed_list = get_sim_departed_veh_id_list()  # 直近stepで投入された（出発した）車両ID
            running_list = get_veh_id_list()  # 現在ネットワーク上を走行中の全車両ID

            current_time = get_sim_time()
            current_sec = int(current_time)
            comm.begin_step(current_time)
            if link is not None:
                comm.receive(link.receive(comm.step))  # ns-3 が前の step までの送信を届けた分（この step から使える）

            # --- 流入締切（ドレーン開始）。混雑で挿入待ちのままの車両を SUMO の挿入キューから除去する。
            # 除去車は canceled（needs 未充足）として計上済みのまま残り、以降はネット上の車両だけを掃き出す ---
            if not inflow_closed and current_time >= self.simulation_time:
                inflow_closed = True
                self._remove_pending_insertions(running_list, arrived_list)

            # --- 到着/未発進/出発処理 と 観測。全車を先に観測し、スナップショット S_t の一貫性を保つ ---
            poplist: list[int] = []  # このstepで到着し self.vehicles から削除する要素インデックス
            active: list[V2CAV] = []  # このstep走行中で観測・調停・制御の対象となる V2CAV
            for index, veh in enumerate(self.vehicles):
                vid = veh.id

                # シミュレーション範囲を出た車両
                if vid in arrived_list:
                    poplist.append(index)
                    if veh.departure_time is None and vid not in departed_list:
                        # 未発進のまま流入締切で remove した車の arrival 通知。退出ではないので統計に入れない
                        # （canceled として計上済みのまま確定する）
                        continue
                    self.exit_vehicles.append(vid)
                    self.emergency_brake_total += veh.emergency_brake_counter
                    veh.record_arrival_time()
                    veh.accumulate_exit_stats(stats, vid in self.collided_ids)
                    mandatory_failures += veh.mandatory_failure_rows(self.env.name, vid in self.collided_ids, "exit")
                    if obstacle_metrics is not None:
                        obstacle_metrics.on_exit(veh)
                    mandatory_requests += veh.mandatory_request_rows(self.env.name, vid in self.collided_ids, "exit")
                    avoidance_requests += veh.avoidance_request_rows(self.env.name, vid in self.collided_ids, "exit")
                    continue

                # 混雑で未発進の車両
                if vid not in running_list:
                    if vid not in self.canceled_vehicles:
                        self.canceled_vehicles.append(vid)
                    continue

                # 発進した車両の出発時刻記録
                if vid in departed_list:
                    veh.record_departure_time()
                    self.total_departed.append(vid)
                    if vid in self.canceled_vehicles:
                        self.canceled_vehicles.remove(vid)

                veh.update_self_observation(zone)  # 自車両の状態更新（区間の中の位置は区間の座標に直す）
                # TODO: ここ本当に必要か，一回で良いのか？
                veh.update_activation(self.env.mainlane_edge)  # 活性化を一度だけ記録
                veh.update_deadline_achievement(self.env.mainlane_edge)  # 締切までに目標到達したら一度だけ記録（F3）
                veh.update_request_speed()  # 未完了の要求の最低速度（要求個票）
                active.append(veh)
                self._update_lane_queue(vid)

                if veh.leader_distance is not None and veh.leader_speed is not None:
                    stats.calculate_TTC(veh.leader_distance, veh.leader_speed, veh.speed)

            # --- 現実性の検査（観測のみ）: 前 step から車線を移った車が、車体の重なる位置へ入っていないか、
            # 横に重なった 2 台が互いの車線へすり抜けていないかを数える ---
            cur_lanes: LanePositions = {
                veh.id: (veh.lane, veh.lane_pos)
                for veh in active
                if veh.road == self.env.mainlane_edge and veh.lane is not None and veh.lane_pos is not None
            }
            overlap, crossing = Feasibility.count_violations(prev_lanes, cur_lanes)
            overlap_lc += overlap
            crossing_lc += crossing
            reversals.update(prev_lanes, cur_lanes, current_time)
            chained.update(prev_lanes, cur_lanes, current_time)
            stranded.update(active, self.env.mainlane_edge)
            min_gap.update((veh.id, veh.leader_distance) for veh in active)
            prev_lanes = cur_lanes

            # --- 突発障害物（位置到達トリガ）。appear_time 以降、指定レーンで pos に到達した最初の車を停止＝障害物化 ---
            if self.obstacle is not None and obstacle_placed_pos is None and current_time >= self.obstacle.appear_time:
                obstacle_target_id, obstacle_placed_pos = self.obstacle.place(
                    active, self.env.mainlane_edge, obstacle_target_id, self.env.mainlane_length, obstacle_cont
                )
                if obstacle_metrics is not None and obstacle_placed_pos is not None:
                    obstacle_metrics.on_placed(obstacle_placed_pos, current_time)
            # 障害物より後方・同一レーンの through 車に必須LC（回避）を動的付与＝エスカレーション（コア機構 §4）。
            # 区間の中の障害物は配置の後から、区間の後ろの障害物は停車に向けた減速の開始から（escalation_front）
            obstacle_front = (
                self.obstacle.escalation_front(
                    active,
                    obstacle_target_id,
                    obstacle_placed_pos,
                    self.env.mainlane_edge,
                    self.env.mainlane_length,
                    obstacle_cont,
                )
                if self.obstacle is not None
                else None
            )
            if self.obstacle is not None and obstacle_front is not None:
                self.obstacle.escalate(
                    active,
                    self.env.mainlane_edge,
                    obstacle_front,
                    obstacle_num_lanes,
                    self.env.through_lanes,
                    self.env.mainlane_length,
                    obstacle_request_from,
                    self.margin(),
                )
            if obstacle_metrics is not None:
                obstacle_metrics.step(active, self.env.mainlane_edge)

            # --- 毎Tc 2フェーズ調停。Phase A（鍵計算）→ Phase B（割当＋役割付与）。Layer2 実行は制御後に行う ---
            # 非協調（off/off-late）は Layer1/Layer2・縦制御を丸ごと行わず SUMO 標準（LC2013・Krauss）に委ねる。
            # 観測・活性化・締切判定・衝突検出（上の per-step 処理）は全ポリシー共通に動き続ける。
            # 路側機は上りで届いた状態報告だけで調停し、割当は下りで各車へ届く（v2/comm.py。理想通信では従来と同じ）。
            tc_accumulator += TIME_STEP
            if not self.policy.is_noncooperative:
                # 車側の実測: 各車は自分の状態と要求を毎 step 知っている（通信を通さない）。Layer2 はこれで動く
                t_start = time.perf_counter_ns()  # 調停の計算時間: 状態の取りまとめ → 鍵（Phase A）→ 割当（Phase B）
                snap = Snapshot.capture(active, current_time, self.env.mainlane_edge)
                local_requests = LCRequest.build_all(snap, self.env.ramp_lanes)
                t_built = time.perf_counter_ns()
                local_keyed = self._order_requests(local_requests)
                t_keyed = time.perf_counter_ns()
                req_by_id = {r.veh_id: r for _, r in local_keyed}
                req_keys = {r.veh_id: k for k, r in local_keyed}
                if comm.own_clock:
                    comm.report_states(snap)  # 上り: 各車が自分の時計で（道路に入った step から Tc ごと）報告する
                if tc_accumulator + 1e-9 >= TC:
                    tc_accumulator = 0.0
                    if not comm.own_clock:
                        comm.report_states(snap)  # 上り: 各車 → 路側機（状態報告）。通信の模擬なので計算時間に含めない
                    t_view = time.perf_counter_ns()
                    rsu_snap = comm.rsu_view(snap)  # 路側機に届いている最新の報告（理想通信では snap そのもの）
                    # Phase A: 路側機の見ている要求を調停ポリシーの順に並べる（EDF＝dist 昇順／優先度なし＝発生順）。
                    # 理想通信では車側の実測と同じなので、上で並べたものを使う（計算時間も上で測ったもの）
                    keyed = local_keyed
                    if rsu_snap is not snap:
                        t_start = t_view  # 路側機が届いた報告から取りまとめる
                        requests = LCRequest.build_all(rsu_snap, self.env.ramp_lanes)
                        t_built = time.perf_counter_ns()
                        keyed = self._order_requests(requests)
                        t_keyed = time.perf_counter_ns()
                    t_arbitrate = time.perf_counter_ns()
                    if self.policy is Policy.EDF:
                        assignments = RSU.arbitrate(keyed, rsu_snap)  # Phase B: 鍵順に提供車を占有印つきで確保
                    else:
                        assignments = RSU.arbitrate_fcfs(keyed, rsu_snap)  # Phase B': 最近傍後続の素朴割当
                    t_assigned = time.perf_counter_ns()
                    arbitration_timing.record(
                        current_time,
                        len(active),
                        len(keyed),
                        len(assignments),
                        t_built - t_start,
                        t_keyed - t_built,
                        t_assigned - t_arbitrate,
                    )
                    comm.send_assignments(assignments)  # 下り: 路側機 → 各車（割当表）
                    if not RSU.keys_unique(keyed):
                        tie_events += 1
                    if not RSU.providers_unique(assignments):
                        double_assign_events += 1
                    if current_sec % 50 == 0 and current_sec != last_request_log_sec:
                        RSU.log_assignments(current_time, keyed, assignments)
                        last_request_log_sec = current_sec
                # 提供車が受け取っている割当で役割を作り直す（提供車=YIELDING / 要求車=LANE_CHANGING）
                believed = comm.believed_assignments(veh.id for veh in active)
                RSU.apply_roles(active, believed)

            # --- 制御（速度）: 追従の候補を積む。traci の速度指令は次 step に反映されるため観測順と独立 ---
            if not self.policy.is_noncooperative:
                for veh in active:
                    veh.control_speed()

            # --- Layer2 実行。changeLane と、入れないときの速度候補（譲り・整列・保持）を積む ---
            if snap is not None:
                by_id = {veh.id: veh for veh in active}
                committed: dict[
                    int, list[tuple[float, float]]
                ] = {}  # この step に確定した車線変更（必須と任意で共有）
                total_lc += Layer2.execute_pairs(believed, req_by_id, by_id, snap, comm, req_keys, committed)
                # 任意の車線変更（速度利得）。必須の車線変更のあとに、同じ確定を見て行う
                Discretionary.execute(by_id, req_by_id, snap, committed, discretionary, zone, comm)

            # --- 速度指令の確定: 追従と Layer2 の候補から次 step の速度を 1 つ決め、全車 1 回だけ setSpeed する ---
            if not self.policy.is_noncooperative:
                for veh in active:
                    rule = veh.apply_speed_command()
                    self.speed_rule_counts[rule] = self.speed_rule_counts.get(rule, 0) + 1
                    veh.record_wait_rule(rule)  # 保持で速度が決まった step を要求ごとに数える（要求個票）
                    if speed_log is not None:
                        speed_log.write(current_time, veh)

            for i in sorted(poplist, reverse=True):
                self.vehicles.pop(i)

            self._add_vehicle()
            if link is not None:
                link.transmit(comm.step, comm.transmissions())  # この step に送った分を ns-3 へ（次の step の前に）

        if link is not None:
            link.close()

        # 障害物指定があったのに最後まで配置できなければ、黙って no-op にせず原因つきで失敗させる
        if self.obstacle is not None and obstacle_placed_pos is None:
            raise RuntimeError(
                f"障害物を配置できませんでした: 指定レーン {self.obstacle.lane} で pos {self.obstacle.pos}m に到達する車両が "
                f"appear_time {self.obstacle.appear_time}s 以降シミュレーション終了まで現れませんでした。"
                "流入量(inflow)・レーン・位置・時刻の指定を確認してください。"
            )

        # 終了時、残車両（running のまま終わった車）の統計を更新。
        # 締切達成も計上＝未完了の stuck 車が要求のみ計上され失敗として現れる（テレポート無効方針 §2.4.1）。
        for veh in self.vehicles:
            if veh.id not in running_list:
                continue
            stats.calculate_vehicle_average_speed("", veh.speed_history)
            self.emergency_brake_total += veh.emergency_brake_counter
            veh.record_deadline_outcome(stats, veh.id in self.collided_ids)
            mandatory_failures += veh.mandatory_failure_rows(self.env.name, veh.id in self.collided_ids, "end")
            mandatory_requests += veh.mandatory_request_rows(self.env.name, veh.id in self.collided_ids, "end")
            avoidance_requests += veh.avoidance_request_rows(self.env.name, veh.id in self.collided_ids, "end")

        stats.write_mandatory_failures(mandatory_failures)
        if obstacle_metrics is not None:
            still_running = [veh for veh in self.vehicles if veh.id in running_list]
            for suffix, rows in obstacle_metrics.summary_rows(still_running, get_sim_time()).items():
                stats.write_sidecar(suffix, rows)
        stats.write_mandatory_requests(mandatory_requests, V2CAV.MANDATORY_REQUEST_FIELDS)
        if self.obstacle is not None:
            stats.write_table("__avoid_requests.csv", avoidance_requests, V2CAV.AVOIDANCE_REQUEST_FIELDS)
        if not self.policy.is_noncooperative:
            stats.write_sidecar("__discretionary.csv", [discretionary.summary_row()])
            stats.write_sidecar("__arbitration.csv", arbitration_timing.cycle_rows())
            stats.write_sidecar("__arbitration_summary.csv", [arbitration_timing.summary_row()])
        # 通信の集計（通信条件と、通信が原因で起きたことの回数）。理想通信の run は V2_COMM_LOG=1 のときだけ書く
        if not self.policy.is_noncooperative and (not comm.is_ideal or os.environ.get("V2_COMM_LOG")):
            rules = {f"rule_{name}": count for name, count in sorted(self.speed_rule_counts.items())}
            stats.write_sidecar("__comm.csv", [{**comm.summary_row(), **rules}])
        canceled_without_collision = [v for v in self.canceled_vehicles if v not in self.collided_ids]

        self._print_simulation_info(running_list)
        print(f"Phase A: Tc rounds with key ties (should be 0): {tie_events}")
        print(f"Phase B: Tc rounds with double-assigned providers (should be 0): {double_assign_events}")
        print(f"Layer2: total instant lane changes executed: {total_lc}")
        print(
            f"Feasibility: lane changes into an occupied position: {overlap_lc}; "
            f"pass-through lane changes: {crossing_lc}; lane changes back within {LC_REVERSAL_WINDOW:g} s: "
            f"{reversals.count} (all should be 0)"
        )
        print(f"Feasibility: vehicles in a lane off their route without an operation: {stranded.count} (should be 0)")
        print(chained.summary_line())
        print(min_gap.summary_line())
        print(
            f"Discretionary: lane changes: {discretionary.lane_changes}; blocked (vehicle-steps) by provider role: "
            f"{discretionary.blocked_provider}; by requester clearance: {discretionary.blocked_clearance}"
        )
        if not self.policy.is_noncooperative:
            print(arbitration_timing.summary_line())
        print(f"Speed: emergency brake events (decel above |MAX_DECEL|): {self.emergency_brake_total}")
        rule_summary = ", ".join(f"{k}={v}" for k, v in sorted(self.speed_rule_counts.items()))
        print(f"Speed: rule counts (vehicle-steps): {rule_summary}")
        print(f"Trace: branch and gate counts: {RuleTrace.summary()}")
        if not comm.is_ideal:
            print(f"Comm: {comm.summary_row()}")
        if speed_log is not None:
            speed_log.close()
        requested, completed, rate = stats.deadline_summary()
        rate_str = f"{rate:.3f}" if rate is not None else "-"
        print(f"Deadline: mandatory-LC completed/requested = {completed}/{requested} (rate {rate_str})")
        if self.obstacle is not None:
            a_requested, a_completed, a_rate = stats.avoidance_summary()
            a_rate_str = f"{a_rate:.3f}" if a_rate is not None else "-"
            print(f"Deadline: avoidance-LC completed/requested = {a_completed}/{a_requested} (rate {a_rate_str})")
        total_collisions, total_involved = self._print_collision_summary()

        results = {
            "total_generated_vehicle": self.veh_id,
            "total_departed_vehicle": self.total_departed,
            "running_vehicle": running_list,
            "exit_vehicle": self.exit_vehicles,
            "canceled_vehicle": canceled_without_collision,
            "traffic_volume": len(self.total_departed) * (3600 / self.simulation_time),
            "total_collisions": total_collisions,
            "total_vehicles_involved": total_involved,
        }
        stats.add_result(self.simulation_time, self.seed, self.inflow_through, self.inflow_mlc, results)
        traci.close()

    def margin(self) -> float:
        """要求を出し始める位置（締切の何 m 手前か）。指定が無ければ環境の既定値。"""
        return self.activation_margin if self.activation_margin is not None else self.env.default_activation_margin()

    def avoidance_margin(self) -> float:
        """突発障害物の回避の要求を出し始める位置（障害物の指定位置の何 m 手前か）。指定が無ければ ACTIVATION_MARGIN。
        環境の既定（``margin``。合流・織り込みでは区間の長さ）には依らない。"""
        return self.activation_margin if self.activation_margin is not None else ACTIVATION_MARGIN

    def _order_requests(self, requests: list[LCRequest]) -> list[KeyedRequest]:
        """Phase A: 要求を調停ポリシーの順に並べる（EDF＝鍵昇順＝dist 小から／優先度なし＝発生順）。"""
        if self.policy is Policy.EDF:
            return EDF.order_requests(requests)
        return FCFS.order_requests(requests)

    def _set_environment(self, zone: Zone) -> None:
        """環境のグループ別流入量（総流入 Q × 必須LC比率 f から展開）に従い、流入時刻を乱数で決定（seed で決定的）。

        区間の長さ（締切 D の基準）は ``Zone.build`` が道路網から測り、環境の定義と照合済み。
        """
        edges = "" if zone.is_single_edge else f" (edges {' + '.join(s.edge for s in zone.spans)})"
        print(
            f"[env] mainlane {self.env.mainlane_edge}{edges}: measured length {zone.length:.2f} m, "
            f"activation margin {self.margin():.1f} m, max speed {zone.max_speed:.2f} m/s"
            + (f", approach {zone.approach.edge} (range starts at {zone.range_start:.1f} m)" if zone.approach else "")
        )
        for group, rate in self.env.group_rates(self.total_inflow, self.mlc_ratio):
            k = int((self.simulation_time / 3600) * rate)

            # ENVIRONMENTS のグループ定義の順序が変わると 同じseed でも流入時刻が変わるため注意
            seconds = sorted(random.sample(range(int(self.simulation_time)), k))

            # 1秒以上間隔を確保（同一stepへの偏りを避ける）
            times: list[float] = [round(n, 1) + 0.1 for n in seconds]
            self.group_depart_times.append(GroupDepartTimes(group, times))
            if group.target_lane is not None:
                self.inflow_mlc += int(rate)  # CSV 用: 必須LC車の流入量
            else:
                self.inflow_through += int(rate)  # CSV 用: 必須LCなし車の流入量
            print(f"depart_times[{group.name}]:", times)

    def _get_depart_lane(self, edge_id: str, allowed_lanes: tuple[int, ...] | None) -> str:
        """グループの投入レーン候補（None=全レーン）の中で待ち行列が最短のレーンを選ぶ（負荷分散）。"""
        lanes_total: int = get_edge_lane_number(edge_id)
        candidates = [str(i) for i in (allowed_lanes if allowed_lanes is not None else range(lanes_total))]
        queue_length = {lane: len(self.lane_queues.get(f"{edge_id}_{lane}", [])) for lane in candidates}
        lanes_without_queue = [lane for lane in candidates if queue_length[lane] == 0]
        if lanes_without_queue:
            return random.choice(lanes_without_queue)
        min_length = min(queue_length.values())
        min_lanes = [lane for lane, length in queue_length.items() if length == min_length]
        return random.choice(min_lanes)

    def _add_vehicle(self) -> None:
        """流入時刻に到達した車両を SUMO に追加し V2CAV を生成する。各車は環境のグループから必須LC仕様を受け取る。"""
        sumo_time = get_sim_time()
        for group, depart_times in self.group_depart_times:
            if sumo_time not in depart_times:
                continue
            default_edge = self.zone.first_edge if self.zone is not None else self.env.mainlane_edge
            depart_edge = group.depart_edge if group.depart_edge is not None else default_edge
            depart_lane = self._get_depart_lane(depart_edge, group.depart_lanes)
            traci.vehicle.add(
                vehID=str(self.veh_id),
                routeID=group.route,
                typeID="CAV",
                departLane=depart_lane,
                departPos="base",
                departSpeed="last",
            )
            operations: list[LCOperation] = []
            if group.target_lane is not None and group.deadline_pos is not None:
                operations.append(
                    LCOperation(
                        target_lane=group.target_lane,
                        deadline_pos=group.deadline_pos,
                        request_from=LCOperation.request_start(group.deadline_pos, self.margin()),
                    )
                )
            self.vehicles.append(
                V2CAV(
                    id=str(self.veh_id),
                    operations=operations,
                    sumo_default_control=self.policy.is_noncooperative,
                    mlc_notice_at_activation=self.policy is Policy.OFF_LATE,
                )
            )
            self.lane_queues.setdefault(f"{depart_edge}_{depart_lane}", []).append(str(self.veh_id))
            self.veh_id += 1

    def _update_lane_queue(self, veh_id: str) -> None:
        """走行を開始した車両を待ち行列から外す。"""
        for queue in self.lane_queues.values():
            if veh_id in queue:
                queue.remove(veh_id)
                return

    def _check_collision(self) -> None:
        """衝突を検出して記録（重複記録は抑制）。"""
        colliding_ids: list[str] = get_colliding_veh_id_list()
        if not colliding_ids:
            return
        collision_time = get_sim_time() - 0.1
        for time_val, vehicles in self.collision_history:
            if abs(time_val - collision_time) < 1.0 and set(vehicles) == set(colliding_ids):
                return
        self.collision_history.append(CollisionEvent(collision_time, colliding_ids))
        self.collided_ids.update(colliding_ids)
        print(f"Collision detected at {collision_time:.1f} between: {', '.join(colliding_ids)}")

    def _should_continue(self) -> bool:
        """流入期間中は常に継続。以降は必須LC が残る間だけドレーン継続（上限 DRAIN_MAX）。

        シミュ終了時刻で打ち切ると、終了直前にゾーンへ入った走行中の必須LC車が「失敗」として
        誤計上される（打ち切りバイアス）。流入は simulation_time で締め切り、ネット上の
        必須LC・回避操作が完了するまで掃き出してから終了する（障害物化した車の操作は対象外）。
        """
        sumo_time = get_sim_time()
        if sumo_time % 10 == 0:
            print("====================================================")
            print("TIME:", sumo_time, " Now:", datetime.now().time())
            print("====================================================")
        if sumo_time < self.simulation_time:
            return True
        if sumo_time >= self.simulation_time + DRAIN_MAX:
            return False
        return self._has_pending_operations()

    def _has_pending_operations(self) -> bool:
        """発進済み・非障害物の車両に未完了の LC 操作（必須・回避）が残っているか（ドレーン終了判定）。"""
        return any(
            veh.departure_time is not None and not veh.is_obstacle and veh.active_operation() is not None
            for veh in self.vehicles
        )

    def _remove_pending_insertions(self, running_list: list[str], arrived_list: list[str]) -> None:
        """流入締切時点で SUMO の挿入キューに残る（未発進の）車両を除去する。

        ドレーン中に遅延挿入されると需要期間（simulation_time）の外で流入が続いてしまうため、
        締切時点で走行中でも到着済みでもない車両＝挿入待ちを SUMO から取り除く。該当車は
        canceled（混雑で投入できなかった需要）として毎step の未発進処理で計上済みのまま確定する。
        """
        on_network = set(running_list) | set(arrived_list)
        removed = 0
        for veh in self.vehicles:
            if veh.id in on_network:
                continue
            traci.vehicle.remove(veh.id)
            removed += 1
        if removed:
            print(f"[drain] inflow closed at t={self.simulation_time:.0f}: removed {removed} pending insertions")

    def _print_simulation_info(self, running_list: list[str]) -> None:
        print("=====================================")
        print("simulation end")
        print("total generated vehicles :", self.veh_id)
        print("running vehicles :", len(running_list))
        print("exit vehicles :", len(self.exit_vehicles))
        print("total departed vehicles :", len(self.total_departed))
        print(f"traffic volume: {len(self.total_departed) * (3600 / self.simulation_time)} pcu/h")
        print("canceled vehicles :", len(self.canceled_vehicles))
        print("=====================================")

    def _print_collision_summary(self) -> tuple[int, int]:
        total_collisions = len(self.collision_history)
        total_vehicles_involved = sum(len(vehicles) for _, vehicles in self.collision_history)
        print("\n=== Collision Summary ===")
        print(f"Total collision events: {total_collisions}")
        print(f"Total vehicles involved: {total_vehicles_involved}")
        for time_val, vehicles in self.collision_history:
            print(f"Time {time_val:.1f}: Collision between vehicles: {', '.join(vehicles)}")
        return total_collisions, total_vehicles_involved
