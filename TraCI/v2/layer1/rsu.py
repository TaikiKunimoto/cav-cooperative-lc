"""Layer1（RSU）の Phase B: 鍵順の提供車割当。

鍵（Phase A の EDF 順）だけではデッドロックフリーは出ない。鍵 ＋「順序通りの割当」で初めて出る
（コア機構_決定事項.md §5）。鍵順（dist 昇順＝最も緊急から）に処理し、各要求車に対し
「次の1段LCの目標車線の後続のうち、鍵が自分より下位（劣位）かつ今Tc未占有 の最近傍」を提供車に確保する。

- 占有印（claimed）で同一提供車の二重割当を防ぐ＝**横取り禁止**。
- 既に上位車の提供車として確保された要求車には、今Tc は提供車を割り当てない（譲歩の伝播・§6）。自分の車線変更は
  止めず、隙間があれば Layer2 で自力で入る。
- 候補は、要求車のすぐ後ろの 1 台だけ（``RSU._find_provider``）。「すぐ後ろ」は、要求車が保持の位置で止まって待つとしても
  その後ろで止まれる車のうち最も近い車（止まれない車は止まった要求車の横を通り過ぎるので、間の車に数えない）。
- 本線へ移る速度まで加速している途中の合流車（``LCRequest.accelerating``）と、次に入る車線の前方に障害物がいる
  要求車（``LCRequest.blocked``）には、まだ提供車を割り当てない（鍵は他の要求車の提供車選びに使う）。
- 締切の手前で止まる位置まで、協調車両を決め始める距離（``Safety.coop_start_distance``）より遠い車線変更車両にも、
  まだ協調車両を割り当てない（``RSU._before_coop_start``。自分で移るのは止めない。鍵はほかの車線変更車両の協調車両
  選びに使う）。
"""

from typing import TYPE_CHECKING

from pydantic import BaseModel, ConfigDict

from status.status import CarAction, CarStatus
from v2.constants import (
    CLC_DECEL,
    CLC_MIN_GAP,
    COOP_YIELD,
    HOLD_END_MARGIN,
    MIN_GAP,
    TIME_STEP,
    VEH_LENGTH,
)
from v2.layer1.priority import Key, KeyedRequest
from v2.layer2.clc import Clc
from v2.layer2.safety import Safety
from v2.lc_request import LCRequest
from v2.snapshot import Snapshot, VehObs
from v2.speed import RuleTrace

if TYPE_CHECKING:
    from v2.v2_cav import V2CAV


class Assignment(BaseModel):
    """1組の割当（要求車 ← 提供車）。"""

    model_config = ConfigDict(frozen=True)

    requester_id: str
    provider_id: str


class RSU:
    """Layer1（路側機）：Phase B の鍵順 提供車割当を行う（状態を持たない静的ロジック）。"""

    @staticmethod
    def arbitrate(keyed: list[KeyedRequest], snap: Snapshot) -> list[Assignment]:
        """Phase B。鍵昇順（dist小から）に提供車を占有印つきで確保し、割当のリストを返す。"""
        if COOP_YIELD <= 0:
            return []  # 要素の除去: 提供車を割り当てない（要求車は自力挿入・整列・保持のみ）
        request_key: dict[str, Key] = {req.veh_id: key for key, req in keyed}
        claimed: set[str] = set()
        assignments: list[Assignment] = []
        for key, req in keyed:
            if req.veh_id in claimed:
                # 既に上位車の提供車として確保済み → 今Tc は自分の提供車を割り当てない（譲歩の伝播）。自力挿入は Layer2 で行う
                RuleTrace.hit("gate:rsu:requester_taken_as_provider")
                continue
            if req.defers_lane_change:
                RuleTrace.hit("gate:rsu:defers_lane_change")
                continue  # 加速の途中の合流車・障害物の手前の車は、まだ隙間を要さない（移れるようになってから割り当てる）
            if RSU._before_coop_start(req):
                RuleTrace.hit("gate:rsu:before_coop_start")
                continue  # 協調車両を決め始める位置より手前（協調減速はまだ要らない。自分で移るのは止めない）
            provider = RSU._find_provider(req, key, snap, claimed, request_key)
            RuleTrace.hit("gate:rsu:assigned" if provider is not None else "gate:rsu:no_provider")
            if provider is not None:
                claimed.add(provider)  # 占有印（横取り禁止）
                assignments.append(Assignment(requester_id=req.veh_id, provider_id=provider))
            # provider が無い＝譲れる枠なし（今Tc は割当なし。次Tc 再試行）
        return assignments

    @staticmethod
    def arbitrate_fcfs(keyed: list[KeyedRequest], snap: Snapshot) -> list[Assignment]:
        """優先度なし（``--policy none``）の Phase B: 発生順に、目標車線の最近傍後続をそのまま提供車にする。

        提案手法の調停要素をすべて外した素朴な協調ペア形成（アブレーション比較の対照条件）::

            - 鍵劣位判定なし … 相手が自分より緊急でも譲らせる
            - 占有印（claimed）なし … 同一提供車の二重割当（横取り）を許す
            - 譲歩の伝播なし … 提供車に確保された要求車にも提供車を割り当てる（displacement なし）
            - 止まった要求車への選び方なし … 常に最近傍（入る場所の手前で止まれるかを見ない）

        障害物（停止車両）だけは除外する（gap を物理的に作れないため。優先度機構とは無関係）。加速の途中の合流車と
        障害物の手前の要求車、協調車両を決め始める位置より手前の車線変更車両にも割り当てない（車の動きの前提で、優先度
        機構とは無関係）。
        """
        if COOP_YIELD <= 0:
            return []
        assignments: list[Assignment] = []
        for _, req in keyed:
            if req.defers_lane_change or RSU._before_coop_start(req):
                continue
            step = 1 if req.direction == CarAction.CHANGE_LEFT else -1
            members = snap.lane_members.get(f"{snap.mainlane_edge}_{req.current_lane + step}", [])  # 縦位置降順
            for vid in members:
                o = snap.obs[vid]
                if o.lane_pos is None or not Safety.is_behind(o.lane_pos, vid, req.current_pos, req.veh_id):
                    continue  # 後続（自分より後ろ）のみ
                if o.is_obstacle:
                    continue  # 障害物（停止車両）は gap を作れないので提供車にしない
                assignments.append(Assignment(requester_id=req.veh_id, provider_id=vid))
                break  # 縦位置降順の最初の後続＝最近傍
        return assignments

    @staticmethod
    def _before_coop_start(req: LCRequest) -> bool:
        """締切の手前で止まる位置（``end_pos`` の HOLD_END_MARGIN 手前）まで、協調車両を決め始める距離
        （``Safety.coop_start_distance``）より遠いか。遠いうちは協調車両を決めない（車線変更車両が自分で移るのは止めない）。"""
        return (req.end_pos - HOLD_END_MARGIN) - req.current_pos > Safety.coop_start_distance()

    @staticmethod
    def _find_provider(
        req: LCRequest,
        my_key: Key,
        snap: Snapshot,
        claimed: set[str],
        request_key: dict[str, Key],
    ) -> str | None:
        """次の1段LCの目標車線で、要求車のすぐ後ろの車が鍵劣位かつ未占有なら、その車を選ぶ。

        「すぐ後ろ」は、要求車が保持の位置（締切か前の障害物の手前）で止まって待つとしても、その後ろで止まれる車
        （``_stops_behind_hold``）のうち最も近い車。前の Tc の提供車を続けるのも同じ式（要求車が入るまで替えない）。
        """
        step = 1 if req.direction == CarAction.CHANGE_LEFT else -1
        next_lane = req.current_lane + step
        members = snap.lane_members.get(f"{snap.mainlane_edge}_{next_lane}", [])  # 縦位置降順

        viable: list[str] = []
        for vid in members:
            o = snap.obs[vid]
            if o.lane_pos is None or not Safety.is_behind(o.lane_pos, vid, req.current_pos, req.veh_id):
                continue  # 後続（自分より後ろ。同じ縦位置なら車両 ID の大きい方）のみ
            if o.is_obstacle:
                continue  # 障害物（停止車両）は gap を作れないので提供車にしない
            if vid in claimed:
                RuleTrace.hit("gate:rsu:skip_claimed")
                continue  # 占有印（横取り禁止）
            other_key = request_key.get(vid)
            if other_key is not None and other_key < my_key:
                RuleTrace.hit("gate:rsu:skip_higher_priority")
                continue  # 相手が自分より緊急（鍵上位）→ 譲ってもらえない。要求なし車は常に譲れる
            # 自分の車線を目指す対向の要求車も、鍵が下位なら提供車になる（対向の 2 台にも専用の規則は無く、ほかの組と同じく譲る。layer2/pair_executor.py の冒頭）
            viable.append(vid)

        if Clc.enabled():
            behind_clc = RSU._behind_predicted(req, members, snap)
            if behind_clc is None:
                return None
            if behind_clc not in viable:
                RuleTrace.hit("gate:rsu6:behind_not_viable")
                return None
            RuleTrace.hit("gate:rsu6:keep" if snap.obs[behind_clc].providing_to == req.veh_id else "gate:rsu6:select")
            return behind_clc

        # 要求車のすぐ後ろ（間に車がいない）の 1 台だけを候補にする。その後ろの車が下がっても、空くのは間の車の
        # 後ろで要求車の後ろは空かないので選ばない（すぐ後ろの車が取られている・譲れないなら誰も選ばない）。
        # 要求車が保持の位置で止まって待つとしても、その後ろで止まれない車は間の車に数えない（その車は止まった
        # 要求車の横を通り過ぎるので、次の車が下がれば要求車の後ろが空く）
        hold = req.end_pos - HOLD_END_MARGIN
        behind: str | None = None
        for vid in members:
            o = snap.obs[vid]
            if o.lane_pos is None or not Safety.is_behind(o.lane_pos, vid, req.current_pos, req.veh_id):
                continue
            if not RSU._stops_behind_hold(hold, o):
                RuleTrace.hit("gate:rsu7:skip_passing")
                continue
            behind = vid
            break
        if behind is None:
            return None
        if behind not in viable:
            RuleTrace.hit("gate:rsu6:behind_not_viable")
            return None
        # 選ぶのも続けるのも、すぐ後ろの車を探した式（_stops_behind_hold）と同じなので、その車をそのまま選ぶ
        RuleTrace.hit("gate:rsu6:keep" if snap.obs[behind].providing_to == req.veh_id else "gate:rsu6:select")
        return behind

    @staticmethod
    def _behind_predicted(req: LCRequest, members: list[str], snap: Snapshot) -> str | None:
        """CLC の式の協調車両の選び方: 1 step 先（今の速度のまま Δt 進めた位置）で、目標車線で車線変更車両のすぐ後ろに
        なる車。後ろに車がいなければ None。

        快適な減速 b（CLC_DECEL）で減速しても車線変更車両の後ろ s0 に付けない車は数えない（その車は車線変更車両の
        横を通り過ぎる）。車線変更車両が今の速度のまま進むとして、車間 − s0 が、相対速度を b で 0 にするまでに詰まる
        距離より短い車。止まった車は後ろへ下がれないので、止まった車線変更車両の横に並んで止まった車（車間が s0 より
        短い）もここで外れて前へ進み、次の車が協調車両になる。
        """
        own = snap.obs.get(req.veh_id)
        own_speed = own.speed if own is not None else 0.0
        own_next = req.current_pos + own_speed * TIME_STEP
        behind: tuple[float, str] | None = None
        for vid in members:
            o = snap.obs[vid]
            if o.lane_pos is None:
                continue
            pos_next = o.lane_pos + o.speed * TIME_STEP
            if not Safety.is_behind(pos_next, vid, own_next, req.veh_id):
                continue
            gap = own_next - VEH_LENGTH - pos_next  # 車線変更車両の後端から協調車両の前端まで
            closing = max(o.speed - own_speed, 0.0)
            if gap - CLC_MIN_GAP < closing**2 / (2 * CLC_DECEL) - 1e-9:
                RuleTrace.hit("gate:clc:skip_passing")
                continue
            if behind is None or Safety.is_behind(behind[0], behind[1], pos_next, vid):
                behind = (pos_next, vid)
        return None if behind is None else behind[1]

    @staticmethod
    def _stops_behind_hold(hold: float, o: VehObs) -> bool:
        """要求車が保持の位置 ``hold``（前端）で止まって待つとしても、車 ``o`` がその後ろで止まれるか（すぐ後ろの車を
        探すときに使う）。反応の遅れのあと COMFORT_DECEL で止まっても、止まった車どうしの挿入の車間
        （``Safety.net_required(0, 0)``）が残る車。
        """
        assert o.lane_pos is not None
        room = hold - VEH_LENGTH - MIN_GAP - o.lane_pos  # 要求車が保持の位置で止まったときの後ろの車間
        return room - Safety.yield_stop_distance(o.speed) >= Safety.net_required(0.0, 0.0)

    @staticmethod
    def apply_roles(active: "list[V2CAV]", assignments: list[Assignment]) -> None:
        """毎Tc フル再構築: 全車の役割を NORMAL にリセットしてから割当結果を反映する。"""
        by_id = {veh.id: veh for veh in active}
        for veh in active:
            veh.status = CarStatus.NORMAL
            veh.providing_to_id = None
            veh.receiving_from_id = None
        for a in assignments:
            requester = by_id.get(a.requester_id)
            provider = by_id.get(a.provider_id)
            if requester is None or provider is None:
                continue
            requester.status = CarStatus.LANE_CHANGING
            requester.receiving_from_id = a.provider_id
            provider.status = CarStatus.YIELDING
            provider.providing_to_id = a.requester_id
        for veh in active:
            if veh.status is not CarStatus.YIELDING:
                veh.yield_for = None  # 提供車でなくなったら譲っている相手を消す

    @staticmethod
    def keys_unique(keyed: list[KeyedRequest]) -> bool:
        """鍵がすべて相異なるか（=同点なし）。ID が一意なので常に True のはず（デッドロックフリー）。"""
        keys = [k for k, _ in keyed]
        return len(set(keys)) == len(keys)

    @staticmethod
    def providers_unique(assignments: list[Assignment]) -> bool:
        """同一提供車が複数の要求車に割り当たっていないか（横取り禁止なら常に True）。"""
        providers = [a.provider_id for a in assignments]
        return len(set(providers)) == len(providers)

    @staticmethod
    def log_assignments(sim_time: float, keyed: list[KeyedRequest], assignments: list[Assignment]) -> None:
        """Phase A/B の結果（EDF順とどの要求車が提供車を得たか）をログ出力する（B4 の検証用）。"""
        amap = {a.requester_id: a.provider_id for a in assignments}
        print(f"[Tc t={sim_time:.1f}] requests={len(keyed)} assigned={len(assignments)}")
        for key, r in keyed:
            print(f"    veh={r.veh_id} dist={key[0]:.1f} k={r.remaining_k} <- provider={amap.get(r.veh_id, '-')}")
