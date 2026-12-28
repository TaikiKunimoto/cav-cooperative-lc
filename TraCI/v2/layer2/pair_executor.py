"""Layer2: 実行。要求車は目標車線に十分なギャップがあれば（協調不要でも）瞬時LCし、無ければ提供車が協調減速で gap を開ける。

挿入が安全（前後二方向 OK）なら ``changeLane`` で瞬時に1段車線変更する。これは**提供車の有無に依らない**：
目標車線が空（合流先の専用車線・疎な車線など）でも、ギャップが安全なら自力で移れる（provider が居ないと一切動けない
旧挙動の修正）。安全でない要求は次の 3 つで解消する::

    1. 提供車の譲り … 入れなかった要求に、Phase B の割当提供車が、要求車を自分の車線の前の車とみなして、
       入れる車間より広い車間（時間車頭・快適な減速）まで下がる（``_follow_requester``）。車間が足りていれば何もしない
       のと同じで、要求車が止まればその後ろで止まる。
    2. 要求車のスロット整列 … 前方の隙間が足りなければ、足りない目標車線の前の車を自分の車線の前の車とみなして、
       入れる車間より広い車間まで下がる（後方だけ足りないときは提供車が下がる）。目標車線の前の車が障害物なら、
       その後ろへは下がらない（止まった障害物に合わせると自分も横で止まる。自分の車線のまま障害物を越え、その先で入る）。
    3. 締切前の保持 … 保持の位置までの距離が ``Safety.hold_region()`` 以下の要求車は、保持の位置を止まった前の車と
       みなして近づく。

隣の車線どうしで互いに相手の車線を目指す 2 台（対向の 2 台。織込みの構造的な組）にも、ほかの組と同じ規則を使う
（専用の規則は無い）。優先度（EDF の鍵）の低い方が高い方の目標車線ですぐ後ろにいれば、路側機がそれを高い方の提供車にし
（``RSU._find_provider``）、ほかの提供車と同じく譲る。低い方が前にいれば、高い方がスロット整列で後ろへずれる。
横に重なった 2 台を同じ step に互いの車線へ移す「入れ替え」は、現実の車にできないので使わない。

合流ランプから続く車線（加速車線・補助車線）にいて、本線へ移る速度まで加速している途中の要求車
（``LCRequest.accelerating``）は、車線変更しない（Layer1 も提供車を割り当てない）。整列と保持は続ける。
次に入る車線の前方・締切の手前に障害物がいる要求車（``LCRequest.blocked``）も同じ扱いで、そのうえ整列もしない
（障害物の後ろに止まった車の隙間に合わせると、自分も止まってしまう）。締切前の保持だけを続け、障害物を越えたあとの
残りの距離で止まれる速度で近づく。

提供車が譲る相手の要求車の状態は、要求車が毎 step 放送する協調メッセージ（車車間。``v2/comm.py``）で
知る。届いていなければ譲らない。理想通信（遅延 0・ロス 0）ではメッセージが同じ step に届き、
通信層が無いときと同じ判断になる。同じ step の確定（``committed``）と、自車線・目標車線の隙間（車載センサ）は通信を通さない。

速度は ``V2CAV.propose`` の候補として出し、``V2CAV.apply_speed_command`` が追従の候補と合わせて毎 step 1 回だけ指令する
（最も遅い候補が勝つ。前車が近いときは追従の最大減速が、譲り・整列・保持より優先される）。
"""

from dataclasses import dataclass
import os
import sys

from utils.traci_wrapper import (
    get_lane_last_step_veh_ids,
    get_lane_length,
    get_lane_max_speed,
    get_veh_acceleration,
    get_veh_lane_id,
    get_veh_neighbors,
    get_veh_speed,
)
from v2.constants import (
    CLC_ACCEL,
    CLC_DECEL,
    CLC_LC_HEADWAY,
    COMFORT_DECEL,
    HOLD_END_MARGIN,
    MAX_ACCEL,
    MAX_DECEL,
    MIN_GAP,
    POSITION_ORDER,
    VEH_LENGTH,
)
from v2.comm import CommLayer, CoopMessage
from v2.layer1.priority import Key
from v2.layer1.rsu import Assignment
from v2.layer2.clc import Clc
from v2.layer2.safety import Safety
from v2.lc_request import LCRequest
from v2.snapshot import Snapshot
from v2.speed import RuleTrace
from v2.v2_cav import V2CAV

if "SUMO_HOME" in os.environ:
    tools = os.path.join(os.environ["SUMO_HOME"], "tools")
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")
import traci


@dataclass(frozen=True)
class InsertionCheck:
    """自力挿入の安全判定の結果（目標車線の先行側・後続側それぞれの隙間が足りたか）。"""

    front_ok: bool
    rear_ok: bool
    followers: tuple[str, ...] = ()  # 目標車線の後ろの車（CLC の式で、入ったあとに時間車頭を戻し始める車）

    @property
    def ok(self) -> bool:
        return self.front_ok and self.rear_ok


class Layer2:
    """Layer2（実行層）：協調減速・スロット整列で gap を確保し、安全なら要求車を瞬時LCする（状態を持たない静的ロジック）。"""

    @staticmethod
    def execute_pairs(
        assignments: list[Assignment],
        req_by_id: dict[str, LCRequest],
        by_id: dict[str, V2CAV],
        snap: Snapshot,
        comm: CommLayer,
        keys: dict[str, Key],
        committed: dict[int, list[tuple[float, float]]] | None = None,
    ) -> int:
        """各要求車を EDF 順に処理し、目標車線に十分なギャップがあれば瞬時LC、残る要求は
        提供車の協調減速 ＋ 要求車のスロット整列で解消を図る。実行したLC数を返す。

        要求は EDF 順（``req_by_id`` は鍵昇順の keyed から構築済み）に処理し、より緊急な要求車が先にスロットを
        確定する。前後二方向の安全（``_insertion_safe_live``＝getNeighbors でジャンクション跨ぎに実測）が満たされていれば
        提供車の有無に依らず changeLane する（空車線・疎な車線へも自力で移れる）。
        同一stepに同じ目標車線へ入る車どうしも、挿入判定と同じ安全車間を取る（``_slot_free``。両側から同じ車線へ入る 2 台が
        挿入判定ではお互いを見ないため）。先に確定するのは鍵の上位の車。``committed`` を渡すと、この step の確定を
        呼び出し側と共有する（あとで任意の車線変更が同じ確定を使う）。
        上位の要求車の提供車を兼ねる要求車が同じ step に自力で車線を移ったときは、その提供車には譲りを出さない
        （目標車線から出ていくので、譲っても上位の要求車の隙間は変わらない）。
        POSITION_ORDER のときは、EDF 順の代わりに縦位置の前から処理する（``_processing_order``）。

        通信（v2/comm.py）: ``assignments`` は提供車が受け取っている割当（理想通信では路側機の割当そのもの）、
        ``req_by_id`` と ``snap`` は車側の今 step の実測、``keys`` は各要求車が自分で計算した調停の鍵。要求車は自力挿入の
        結果を協調メッセージ（車車間）で放送する。提供車が譲る相手の状態は、届いた最新のメッセージで知る。
        """
        providers_of: dict[
            str, list[str]
        ] = {}  # 要求車 -> その要求車の提供車だと思っている車（理想通信では高々 1 台）
        for a in assignments:
            providers_of.setdefault(a.requester_id, []).append(a.provider_id)
        lc_count = 0
        if committed is None:
            committed = {}  # 今stepで確定した target_lane -> (縦位置, 速度) のリスト
        changed: set[str] = set()  # 今stepで車線を移った要求車
        unresolved: list[LCRequest] = []  # 通常挿入が不可だった要求（処理順を保持）
        checks: dict[str, InsertionCheck] = {}  # 通常挿入が不可だった要求の、前後どちらの隙間が足りなかったか
        waiting: set[str] = set()  # 今は車線を移れない（つなぎ目の内部レーン・目標の車線が無い edge にいる）要求車
        for req in Layer2._processing_order(req_by_id):  # 既定は EDF 順（鍵昇順）
            requester = by_id.get(req.veh_id)
            if requester is None:
                continue
            if requester.road != snap.mainlane_edge or requester.lane != req.current_lane:
                # 要求の鮮度: 調停（Tc）の後に本線を出た／レーンが変わった車の古い要求は実行しない
                # （Tc > step のとき。古い要求の changeLane は車線数の少ない edge で例外になる）
                continue
            target_lane = Safety.next_lane(req)
            sumo_target = requester.sumo_lane_for(target_lane)
            if sumo_target is None:
                # 今は移れない: 区間のつなぎ目（内部レーン）にいる、または今いる edge に目標の車線が無い（複数の edge の区間と、
                # 区間の手前の本線）。挿入判定・整列はせず（目標の車線の隣の車を引けない）、要求は出したまま締切前の保持は続ける。
                # 判定していない側は足りているものとして放送する（提供車は要求車の後ろに隙間を保つ）
                unresolved.append(req)
                checks[req.veh_id] = InsertionCheck(front_ok=True, rear_ok=True)
                waiting.add(req.veh_id)
                comm.publish(
                    Layer2._coop_message(requester, req, target_lane, checks[req.veh_id], False, keys[req.veh_id])
                )
                continue
            going_right = target_lane < req.current_lane
            if Clc.enabled():
                check = Layer2._insertion_check_clc(requester, going_right)
            else:
                check = Layer2._insertion_check_live(requester.id, requester.speed, going_right)
            # 加速の途中の合流車・障害物の手前の車は入らない（整列のために判定の結果だけ残す）
            resolved = (
                not req.defers_lane_change
                and check.ok
                and Layer2._slot_free(committed, target_lane, req.current_pos, requester.speed)
                and (not Clc.enabled() or Clc.can_change_again(requester.last_lane_change, snap.sim_time))
            )
            if resolved:
                traci.vehicle.changeLane(requester.id, sumo_target, 0)
                committed.setdefault(target_lane, []).append((req.current_pos, requester.speed))
                changed.add(requester.id)
                lc_count += 1
                if Clc.enabled():
                    # 車線変更車両と新しい後ろの車は、時間車頭を車線変更の間の値から戻し始める
                    requester.last_lane_change = snap.sim_time
                    requester.clc_relax_since = snap.sim_time
                    for fid in check.followers:
                        if fid in by_id:
                            by_id[fid].clc_relax_since = snap.sim_time
            else:
                unresolved.append(req)
                checks[req.veh_id] = check
            comm.publish(Layer2._coop_message(requester, req, target_lane, check, resolved, keys[req.veh_id]))

        handled: set[str] = set()
        for req in unresolved:
            requester = by_id[req.veh_id]
            for provider_id in providers_of.get(req.veh_id, []):
                # 入れなかった要求に提供車が下がる（要求車の後ろに入れる車間より広い車間を保つ）
                Layer2._yield_on_message(provider_id, req.veh_id, by_id, comm, changed)
            handled.add(req.veh_id)
            check = checks[req.veh_id]
            # 目標レーンのスロットに自分を縦方向で整列させ、挿入成功率を上げる（障害物の手前の車はしない）
            if not req.blocked and req.veh_id not in waiting:
                Layer2._requester_align_to_slot(requester, req, check, by_id)
            if Layer2._hold_pos(req) - req.current_pos <= Layer2._hold_region():
                # 締切間近でなお挿入不可: 保持の位置で止まれる速度を上限にして lane-drop 端の急停止を防ぐ（整列は続ける）
                Layer2._hold_before_deadline(requester, req)
        # 要求車が既に入った・要求が消えた後も、提供車に届いている情報が古いままのときは、その情報で譲る。
        # 理想通信では届く情報が今 step のもの（入った要求車は解決済み）なので、ここで譲ることはない
        for requester_id, provider_ids in providers_of.items():
            if requester_id in handled:
                continue
            for provider_id in provider_ids:
                if Layer2._yield_on_message(provider_id, requester_id, by_id, comm, changed):
                    comm.yields_stale += 1
        return lc_count

    @staticmethod
    def _processing_order(req_by_id: dict[str, LCRequest]) -> list[LCRequest]:
        """Layer2 で要求を処理する順。既定は EDF 順（``req_by_id`` は鍵昇順の keyed から構築済み）。

        POSITION_ORDER のときは縦位置の前から（同じ位置なら車両 ID の小さい方から）。同じ step に同じ車線へ入る車の
        どちらを先に確定するか（``_slot_free``）に効く。
        """
        requests = list(req_by_id.values())
        if POSITION_ORDER > 0:
            requests.sort(key=lambda r: (-r.current_pos, int(r.veh_id)))
        return requests

    @staticmethod
    def _coop_message(
        requester: V2CAV, req: LCRequest, next_lane: int, check: InsertionCheck, resolved: bool, key: Key
    ) -> CoopMessage:
        """要求車が放送する協調メッセージ（自力挿入の結果つき）。"""
        return CoopMessage(
            veh_id=requester.id,
            lane=req.current_lane,
            lane_pos=req.current_pos,
            speed=requester.speed,
            next_lane=next_lane,
            deadline_pos=req.deadline_pos,
            hold_pos=Layer2._hold_pos(req),
            key=key,
            accelerating=req.accelerating,
            blocked=req.blocked,
            resolved=resolved,
            accel=requester.recent_accel(),
        )

    @staticmethod
    def _yield_on_message(
        provider_id: str,
        requester_id: str,
        by_id: dict[str, V2CAV],
        comm: CommLayer,
        changed: set[str],
    ) -> bool:
        """提供車が、割当で知った要求車から届いた最新の協調メッセージを見て譲る（``_follow_requester``）。譲ったら True。

        メッセージが届いていない（遅延中・ロス・TTL 切れ）ときと、要求車が解決済みのときは譲らない。提供車を兼ねる要求車が
        今 step に自力で車線を移ったときも譲らない（もう目標車線にいない）。要求車の位置・速度はメッセージの値（送信時点）を使う。
        """
        provider = by_id.get(provider_id)
        if provider is None or provider_id in changed:
            RuleTrace.hit("gate:yield:no_provider_or_changed")
            return False
        message = comm.coop_from(requester_id, provider_id)
        if message is None:
            comm.yields_no_info += 1
            RuleTrace.hit("gate:yield:no_message")
            return False
        if message.resolved:
            RuleTrace.hit("gate:yield:resolved")
            return False
        RuleTrace.hit("gate:yield:simple_follow")
        Layer2._follow_requester(provider, message)
        return True

    @staticmethod
    def _follow_requester(provider: V2CAV, message: CoopMessage) -> None:
        """提供車の譲り: 提供車は要求車を自分の車線の前の車とみなし、入れる車間より広い車間（時間車頭・快適な減速。
        ``Safety.make_room_speed``）を保つ。車間が足りていれば目標は要求車より速く、何もしないのと同じ。要求車が止まれば、
        その後ろで止まる。
        """
        if provider.lane_pos is None:
            return
        provider.yield_for = message.veh_id
        if Clc.enabled():
            # 1 step 先に、車線変更車両の後ろの s0 ＋ 自分の速度 × T_m の位置に着く加速度（快適な減速・最大加速度で挟む）
            accel = Clc.coop_accel(provider.lane_pos, provider.speed, message.lane_pos, message.speed, message.accel)
            provider.propose("yield", Clc.next_speed(provider.speed, accel), CLC_DECEL, accel=CLC_ACCEL, tag="clc")
            return
        gap = message.lane_pos - VEH_LENGTH - provider.lane_pos - MIN_GAP
        provider.propose("yield", Safety.make_room_speed(gap, message.speed), COMFORT_DECEL, tag="simple_follow")

    @staticmethod
    def _slot_free(
        committed: dict[int, list[tuple[float, float]]], target_lane: int, pos: float, speed: float
    ) -> bool:
        """今step、同じ目標車線へ確定した車線変更と、挿入判定と同じ安全車間が取れるか（同時LC衝突を防ぐ）。

        確定した車（縦位置 q・速度 w）は目標車線にいるものとみなし、前にいれば ``Safety.net_required(v, w)``、後ろにいれば
        ``Safety.net_required(w, v)`` を minGap 控除済みの車間に求める（縦位置は前端基準）。両側の車線から同じ車線へ入る
        2 台は、挿入判定（getNeighbors）ではお互いが見えない。位置の重なりだけを見ていたときは、間が 4 m・速度差 8 m/s の
        2 台が同じ step に入って追突した。
        """
        if Clc.enabled():
            # CLC の式: 車線変更の安全の判定（IDM の加速度が −b_safe 以上）を、確定した車とのあいだにも求める
            v_ref = Safety.max_speed()
            for q, w in committed.get(target_lane, []):
                if q >= pos:
                    if not Clc.safe_after_change(q - VEH_LENGTH - pos, speed, 0.0, w, 0.0, v_ref):
                        return False
                elif not Clc.safe_after_change(pos - VEH_LENGTH - q, w, 0.0, speed, 0.0, v_ref):
                    return False
            return True
        for q, w in committed.get(target_lane, []):
            if q >= pos:
                if (q - VEH_LENGTH) - pos - MIN_GAP < Safety.net_required(speed, w):
                    return False
            elif (pos - VEH_LENGTH) - q - MIN_GAP < Safety.net_required(w, speed):
                return False
        return True

    @staticmethod
    def _hold_region() -> float:
        """締切の手前で止まるための減速を始める、保持の位置までの距離（CLC の式では前の車を探す範囲と同じ通信の範囲）。"""
        return Clc.lookahead() if Clc.enabled() else Safety.hold_region()

    @staticmethod
    def _hold_pos(req: LCRequest) -> float:
        """要求車が保持で止まる位置。前端が行ける最後の位置（``LCRequest.end_pos``: 締切か、自分の車線の前の障害物の
        後端の minGap 手前の近い方）の HOLD_END_MARGIN 手前。締切は車線のつながりの端と重なるので、端に着く前に止める。"""
        return req.end_pos - HOLD_END_MARGIN

    @staticmethod
    def _insertion_check_live(veh_id: str, ego_speed: float, going_right: bool) -> InsertionCheck:
        """目標車線（going_right で左右決定）の実・後続/前走を getNeighbors で取得し、前後二方向の安全ギャップを満たすか判定する。

        snapshot（mainlane_edge 限定）と違い、フィーダーedge・内部ジャンクション車線から流入してくる車も
        getNeighbors がジャンクションを跨いで返すため、入口で流入車を見落とすブラインドスポット衝突を防ぐ。
        dist は minGap 込みの実ギャップ（重なりは負）。

        必要ギャップは ``Safety.net_required``（後ろの車が反応の遅れのあと最大減速 |MAX_DECEL| で止まっても、|MAX_DECEL|
        で止まる前の車に追突しない車間）。**getNeighbors の dist は minGap 控除済み**（バンパー間 − minGap。重なりは負）
        なので、minGap は足さない（足すと二重取りになり、低速・高密度域でバンパー間 2×minGap を要求してしまう
        ＝詰まった車列への挿入が構造的に不可能になる）::

            dist ≥ Safety.net_required(v_back, v_front)

        - 後続側: v_back=後続速度, v_front=ego 速度（ego が最大減速しても後続が止まれる車間）。
        - 先行側: v_back=ego 速度, v_front=先行速度（ego が先行へ追突しない車間）。
        満たさない側を結果に残す（先行側の不足なら要求車の整列で解く）。
        """
        lat = 1 if going_right else 0  # bit1: 左=0 / 右=1
        rear_ok = all(
            dist >= Safety.net_required(get_veh_speed(nid), ego_speed)
            for nid, dist in get_veh_neighbors(veh_id, lat)  # 後続（bit2=0）: ego が止まっても後続が止まれる車間
        )
        front_short = max(
            (
                Safety.net_required(ego_speed, get_veh_speed(nid)) - dist
                for nid, dist in Layer2._front_neighbors(
                    veh_id, going_right, ego_speed
                )  # 先行: ego が先行へ追突しない車間
            ),
            default=0.0,
        )
        return InsertionCheck(front_ok=front_short <= 0.0, rear_ok=rear_ok)

    @staticmethod
    def _insertion_check_clc(requester: V2CAV, going_right: bool) -> InsertionCheck:
        """CLC の式の挿入判定（MOBIL の安全の判定）。車線変更のあと、新しい後ろの車が車線変更車両に付いたときと、
        車線変更車両が目標車線の前の車に付いたときの IDM の加速度（時間車頭 CLC_LC_HEADWAY）が、どちらも −b_safe 以上なら
        入れる（``Clc.safe_after_change``。各車は今の加速度で 1 step 先へ進めて数える）。getNeighbors の距離は minGap
        控除済みなので、``Clc.sumo_min_gap`` を足してバンパーの間の車間にする。v_ref は各車の車線の制限速度。
        """
        min_gap = Clc.sumo_min_gap()
        v_ego, a_ego = requester.speed, requester.recent_accel()
        v_ref_ego = get_lane_max_speed(requester.lane_id) if requester.lane_id is not None else Safety.max_speed()
        lat = 1 if going_right else 0
        followers = get_veh_neighbors(requester.id, lat)
        rear_ok = all(
            Clc.safe_after_change(
                dist + min_gap,
                get_veh_speed(nid),
                get_veh_acceleration(nid),
                v_ego,
                a_ego,
                get_lane_max_speed(get_veh_lane_id(nid)),
            )
            for nid, dist in followers
        )
        front_ok = all(
            Clc.safe_after_change(
                dist + min_gap, v_ego, a_ego, get_veh_speed(nid), get_veh_acceleration(nid), v_ref_ego
            )
            for nid, dist in Layer2._front_neighbors(requester.id, going_right, v_ego)
        )
        return InsertionCheck(front_ok=front_ok, rear_ok=rear_ok, followers=tuple(nid for nid, _ in followers))

    @staticmethod
    def _front_neighbors(veh_id: str, going_right: bool, ego_speed: float) -> list[tuple[str, float]]:
        """目標車線の先行車を (ID, minGap 控除済みの距離) で返す: getNeighbors の先行に、目標車線の先
        （ジャンクションの内部レーンと次の edge）にいる車を足す（同じ車は近い方の距離を採る）。

        getNeighbors は、今のレーンがルート上で続かない車（合流の加速車線・織り込みの出口側レーンの終端で止まった
        要求車など）に対して、目標車線の先でジャンクションに入った車を返さないことがある。見落とすと、その車の
        すぐ後ろに入って junction collision になる（385 run の衝突 1 件。壁で止まった要求車が、ジャンクションに
        入りかけた先行車の 2.6 m 後ろに入った）。
        """
        lat = 1 if going_right else 0
        fronts = dict(get_veh_neighbors(veh_id, lat | 2))  # 先行（bit2=1）
        for nid, dist in Layer2._leaders_beyond_edge(veh_id, going_right, ego_speed):
            if nid not in fronts or dist < fronts[nid]:
                fronts[nid] = dist
        return list(fronts.items())

    @staticmethod
    def _leaders_beyond_edge(veh_id: str, going_right: bool, ego_speed: float) -> list[tuple[str, float]]:
        """目標車線の先（ルート上で続くジャンクションの内部レーンと次の edge）で最も手前にいる車を、link ごとに 1 台返す。

        距離は getNeighbors と同じく minGap 控除済み（目標車線の残り長 ＋ その車の後端までの位置 − minGap）。
        目標車線の終端までが、どれだけ近い先行車でも判定に効かない距離（停止した先行車に対する必要量 ＋ minGap）より
        遠いときは調べない。
        """
        edge = traci.vehicle.getRoadID(veh_id)
        target_lane = traci.vehicle.getLaneIndex(veh_id) + (-1 if going_right else 1)
        lane_id = f"{edge}_{target_lane}"
        remaining = get_lane_length(lane_id) - traci.vehicle.getLanePosition(veh_id)
        min_gap = Clc.sumo_min_gap()
        if Clc.enabled():
            # 止まった先行車でも、IDM の望む車間（車線変更の間の時間車頭）より遠ければ判定に効かない
            reach = Clc.desired_gap(ego_speed, ego_speed, CLC_LC_HEADWAY)
        else:
            reach = Safety.net_required(ego_speed, 0.0) + MIN_GAP
        if remaining > reach:
            return []
        route = set(traci.vehicle.getRoute(veh_id))
        found: list[tuple[str, float]] = []
        for link in traci.lane.getLinks(lane_id):
            approached, via = str(link[0]), str(link[4])
            if approached.rsplit("_", 1)[0] not in route:
                continue  # ルート上で続かない分岐（出口側など）の車は先行車ではない
            via_length = get_lane_length(via) if via else 0.0
            for lane, offset in ((via, remaining), (approached, remaining + via_length)):
                ids = get_lane_last_step_veh_ids(lane) if lane else []
                if not ids:
                    continue
                nid = min(ids, key=lambda v: float(traci.vehicle.getLanePosition(v)))
                gap = (
                    offset + float(traci.vehicle.getLanePosition(nid)) - float(traci.vehicle.getLength(nid)) - min_gap
                )
                found.append((nid, gap))
                break  # この link では最も手前の 1 台だけ
        return found

    @staticmethod
    def _hold_before_deadline(requester: V2CAV, req: LCRequest) -> None:
        """挿入できていない要求車に、保持の位置（締切 D の HOLD_END_MARGIN 手前。STAGE_HOLD のときは次の 1 段の締切の
        手前）を止まった前の車とみなした速度の上限を与える（ふだんの車間で近づき、足りなければ安全に要る速度まで下げる）。

        分岐直前まで巡航して SUMO トポロジー（teleport 無効の lane-drop）で急停止するのを避ける挙動品質（F5）。
        上限なので、整列・挿入はそのまま続く。候補として出すので前車が近ければ追従の最大減速が勝つ。
        保持の位置を越えてしまったとき（2 回以上移る車が中間の締切を越えた、離散の 1 step で行き過ぎた）は、そこで
        止まる（上限 0）。保持の位置は車線の端の手前なので、端に着く前に止まり、SUMO の端の停止に任せない。
        """
        remaining = (
            Layer2._hold_pos(req) - req.current_pos
        )  # 保持の位置までの残距離（要求は road==mainlane の同一フレームで生成）
        if Clc.enabled():
            # CLC の式: 行ける最後の位置（締切か前の障害物の手前。end_pos）に止まった仮の前の車を置き、IDM で近づく
            gap = req.end_pos - req.current_pos
            if gap <= 0:
                requester.propose("hold", 0.0, abs(MAX_DECEL), tag="past_end")
                return
            v_ref = get_lane_max_speed(requester.lane_id) if requester.lane_id is not None else Safety.max_speed()
            headway = Clc.headway(requester.clc_relax_since, requester.sim_time)
            accel = Clc.idm_accel(requester.speed, v_ref, gap, 0.0, headway)
            requester.propose("hold", Clc.next_speed(requester.speed, accel), abs(MAX_DECEL), tag="clc")
            return
        if remaining <= 0:
            requester.propose("hold", 0.0, abs(MAX_DECEL), tag="past_hold_pos")
            return
        # 保持の位置を止まった前の車とみなす（ふだんの車間で近づき、足りなければ安全に要る速度まで下げる）
        requester.propose("hold", Safety.comfort_speed(remaining, 0.0), COMFORT_DECEL, tag="comfort")
        requester.propose("hold", Safety.reaction_safe_speed(remaining, 0.0), abs(MAX_DECEL), tag="safe")

    @staticmethod
    def _tied_behind(nid: str, requester: V2CAV) -> bool:
        """目標車線の先行として返った車 ``nid`` が、要求車と縦位置がちょうど同じで、前後の決め方（``Safety.is_behind``。
        車両 ID の大きい方が後ろ）では後ろの車か。SUMO は縦位置が同じ隣の車をどちらからも先行として返す。"""
        # nid は SUMO の値で返るので、区間の座標ではなく SUMO の edge・縦位置で比べる（区間の始まりが 0 でない edge でも合う）
        if requester.sumo_lane_pos is None or traci.vehicle.getRoadID(nid) != requester.sumo_road:
            return False
        pos = float(traci.vehicle.getLanePosition(nid))
        return pos == requester.sumo_lane_pos and Safety.is_behind(pos, nid, requester.sumo_lane_pos, requester.id)

    @staticmethod
    def _requester_align_to_slot(
        requester: V2CAV, req: LCRequest, check: InsertionCheck, by_id: dict[str, V2CAV]
    ) -> None:
        """要求車自身を目標レーンのスロットに縦方向で整列させる（合流のための自己速度調整）。

        前方が足りないときだけ、足りない先行（対向要求車か通常の流れかを問わない）を自車線の前の車とみなして、
        ふだんの車間（``Safety.make_room_speed``）まで COMFORT_DECEL で下がる。後方だけ足りないときは何もしない
        （協調車両が下がる）。候補として出すので own leader が近ければ追従の最大減速が勝つ。

        先行のうち、縦位置がちょうど同じで後ろとする車（``_tied_behind``）と障害物（``is_obstacle``）は外す。
        止まった障害物の後ろへ下がると、自分も障害物の横で止まり、自分の車線の後ろを塞ぐ。障害物を越えてから入る
        （挿入判定は障害物も見るので、重なる・近すぎる位置には入らない）。
        """
        if requester.speed <= 0:
            return
        going_right = Safety.next_lane(req) < req.current_lane
        fronts = [
            (nid, dist, get_veh_speed(nid))
            for nid, dist in Layer2._front_neighbors(requester.id, going_right, requester.speed)
            if not Layer2._tied_behind(nid, requester)
            and not (nid in by_id and by_id[nid].is_obstacle)  # 障害物の後ろへは下がらない（越えてから入る）
        ]
        if Clc.enabled():
            # CLC の式: 目標車線の前の車にも IDM（車線変更の間の時間車頭）で付く。その車は同じ車線の前の車ではないので、
            # 減速は協調車両と同じ快適な減速 CLC_DECEL まで（前が足りているかによらず、入れないあいだはいつも）
            v_ref = get_lane_max_speed(requester.lane_id) if requester.lane_id is not None else Safety.max_speed()
            for _, dist, v in fronts:
                accel = Clc.idm_accel(requester.speed, v_ref, dist + Clc.sumo_min_gap(), v, CLC_LC_HEADWAY)
                accel = max(accel, -CLC_DECEL)
                requester.propose(
                    "align", Clc.next_speed(requester.speed, accel), CLC_DECEL, accel=MAX_ACCEL, tag="clc"
                )
            return
        # 前が足りないときだけ、足りない目標車線の前の車を前の車とみなして、入れる車間より広い車間へ下がる
        if not check.front_ok:
            for _, dist, v in fronts:
                if dist < Safety.net_required(requester.speed, v):
                    requester.propose("align", Safety.make_room_speed(dist, v), COMFORT_DECEL, tag="front")
