"""安全ギャップ G_req（式C）と、次の1段LCの目標車線計算。

G_req = 空走(v×δ) + 制動距離 + minGap。人間の反応時間(0.75s)は除き、空走は通信遅延 δ（理想 δ=0 でゼロ）。
挿入時の前後二方向の安全判定は、フィーダー流入車も見えるよう実測（getNeighbors）で行うため Layer2（pair_executor）に置く。
"""

import math
from typing import ClassVar

from status.status import CarAction
from v2.constants import (
    ACTUATION_DELAY,
    COMFORT_DECEL,
    DELAY,
    FRICTION_COEFFICIENT,
    MAX_ACCEL,
    MAX_DECEL,
    MIN_GAP,
    RELAX_TIME,
    TIME_HEADWAY,
    TIME_STEP,
    VEH_LENGTH,
)
from v2.lc_request import LCRequest

# 反応の遅れ τr: 判定の step の次に指令が効き（1 step）、実車の加減速の遅れを足す
REACTION_LAG: float = TIME_STEP + ACTUATION_DELAY
if not TIME_HEADWAY > REACTION_LAG:
    raise ValueError(
        f"TIME_HEADWAY は反応の遅れより長くする必要があります（TIME_HEADWAY={TIME_HEADWAY}, τr={REACTION_LAG}）"
    )
if not 0 < COMFORT_DECEL <= abs(MAX_DECEL):
    raise ValueError(
        f"COMFORT_DECEL は 0 より大きく |MAX_DECEL| 以下にしてください（{COMFORT_DECEL}, {abs(MAX_DECEL)}）"
    )


class Safety:
    """安全層：安全ギャップ G_req（式C）と次の1段LCの目標車線（静的ロジック）。持つ状態は、run の始めに道路から
    決める最高速度（``set_max_speed``）だけ。"""

    _max_speed: ClassVar[float | None] = None

    @classmethod
    def set_max_speed(cls, speed: float) -> None:
        """車の最高速度 [m/s] を置く。run の始めに、区間と手前の本線の車線の制限速度の最大（``Zone.max_speed``）を渡す。
        車は車線の制限速度まで出す（``V2CAV`` の速度指令）ので、これがどの車も超えない速さになる。"""
        if not speed > 0:
            raise ValueError(f"最高速度は 0 より大きくしてください（受け取り {speed}）")
        cls._max_speed = speed

    @classmethod
    def max_speed(cls) -> float:
        """車の最高速度 [m/s]（``set_max_speed`` で置いた値）。"""
        if cls._max_speed is None:
            raise ValueError("最高速度が置かれていません（run の始めに Safety.set_max_speed を呼んでください）")
        return cls._max_speed

    @staticmethod
    def g_req(speed: float) -> float:
        """安全ギャップ G_req（式C）= 空走(v×δ) + 制動距離 + minGap。δ=0（理想通信）で空走項はゼロ。"""
        speed_kmh = speed * 3.6
        reaction = speed * DELAY
        braking = (speed_kmh**2) / (254.016 * FRICTION_COEFFICIENT)
        return reaction + braking + MIN_GAP

    @staticmethod
    def net_required(v_back: float, v_front: float) -> float:
        """車線変更で入るのに要る車間（minGap 控除済み）。挿入判定・同じ step の挿入どうしの車間（Layer2）・止まった車どうしの
        入れる車間（``net_required(0, 0)``）がこの 1 本の定義を使う。

        後ろの車は車線変更に気づく前の 1 step に加速しているかもしれないので、その分 ``MAX_ACCEL·TIME_STEP`` を
        後ろの車の速度に足し、反応の遅れ τr のあと |MAX_DECEL| で止まっても、|MAX_DECEL| で止まる前の車に追突しない車間::

            u·τr + max(0, (u² − v_front²) / (2·|MAX_DECEL|))   （u = v_back + MAX_ACCEL·TIME_STEP）
        """
        u = v_back + MAX_ACCEL * TIME_STEP
        return u * REACTION_LAG + max(0.0, (u**2 - v_front**2) / (2 * abs(MAX_DECEL)))

    @staticmethod
    def safe_speed(gap: float, v_front: float, lag: float, decel: float) -> float:
        """前の車が decel で止まっても、lag のあいだ進んでから decel で止まれば最小車間距離を残せる最大の速度。

        v·lag + v²/(2·decel) ≦ gap + v_front²/(2·decel) を満たす最大の v（gap は minGap 控除済み。負なら 0 を返しうる）::

            −decel·lag + √((decel·lag)² + v_front² + 2·decel·gap)
        """
        disc = (decel * lag) ** 2 + v_front**2 + 2 * decel * gap
        if disc <= 0:
            return 0.0
        return max(0.0, -decel * lag + math.sqrt(disc))

    @staticmethod
    def comfort_speed(gap: float, v_front: float, headway: float = TIME_HEADWAY) -> float:
        """ふだんの車間（時間車頭 headway・快適な減速 COMFORT_DECEL）を保つ速度。"""
        return Safety.safe_speed(gap, v_front, headway, COMFORT_DECEL)

    @staticmethod
    def relax_start_headway(gap: float, speed: float) -> float:
        """前の車が替わったときの時間車頭の始まり: そのときの時間車頭（車間 ÷ 速度）を τr〜TIME_HEADWAY に収めた値。"""
        if speed <= 0:
            return TIME_HEADWAY
        return min(TIME_HEADWAY, max(REACTION_LAG, gap / speed))

    @staticmethod
    def relaxed_headway(start: float, elapsed: float) -> float:
        """前の車が替わってから elapsed 秒の時間車頭（start から TIME_HEADWAY へ RELAX_TIME かけて直線で戻す）。"""
        if RELAX_TIME <= 0 or elapsed >= RELAX_TIME:
            return TIME_HEADWAY
        return start + (TIME_HEADWAY - start) * max(0.0, elapsed) / RELAX_TIME

    @staticmethod
    def reaction_safe_speed(gap: float, v_front: float) -> float:
        """安全に要る速度の上限（反応の遅れ τr・最大減速 |MAX_DECEL|）。"""
        return Safety.safe_speed(gap, v_front, REACTION_LAG, abs(MAX_DECEL))

    @staticmethod
    def make_room_speed(gap: float, v_front: float) -> float:
        """横の車線の車（協調車両から見た車線変更車両、整列する車線変更車両から見た目標車線の前の車）が
        入れる車間を作る速度。挿入判定と同じく、気づく前の 1 step の加速の分を引き、時間車頭・快適な減速で数える。

        こうして保つ車間は挿入判定の車間より必ず広い（TIME_HEADWAY > τr、COMFORT_DECEL ≦ |MAX_DECEL|）ので、
        有限の時間で挿入判定を越える。
        """
        return max(0.0, Safety.comfort_speed(gap, v_front) - MAX_ACCEL * TIME_STEP)

    @staticmethod
    def follow_gap(v: float, v_front: float) -> float:
        """前の車（速度 v_front）にふだんの車間で付いていく車が、速度 v から下げ始める控除済みの車間
        v·TIME_HEADWAY ＋ (v² − v_front²)/(2·COMFORT_DECEL)（``comfort_speed(gap, v_front) = v`` を gap について解いたもの）。"""
        return v * TIME_HEADWAY + (v**2 - v_front**2) / (2 * COMFORT_DECEL)

    @staticmethod
    def hold_distance(v: float) -> float:
        """止まった前の車（保持の位置を含む）へ近づく車が、速度 v から下げ始める控除済みの距離
        ``follow_gap(v, 0)``。"""
        return Safety.follow_gap(v, 0.0)

    @staticmethod
    def yield_stop_distance(v: float) -> float:
        """協調車両に選ばれた車が、役を知ってから快適な減速で止まるまでに進む距離。挿入の判定と同じく、
        知るまでの 1 step に最大加速度で上がりうる u = v ＋ MAX_ACCEL·TIME_STEP で、反応の遅れのあと止まる
        u·REACTION_LAG ＋ u²/(2·COMFORT_DECEL)。"""
        u = v + MAX_ACCEL * TIME_STEP
        return u * REACTION_LAG + u**2 / (2 * COMFORT_DECEL)

    @staticmethod
    def leader_lookahead() -> float:
        """前の車を探す距離。最高速度で走る車の速度を、止まった前の車が変え始める距離（これより遠い車は
        速度を変えない）: minGap ＋ ``hold_distance(max_speed())``。"""
        return MIN_GAP + Safety.hold_distance(Safety.max_speed())

    @staticmethod
    def hold_region() -> float:
        """締切前の保持を始める、保持の位置までの距離。前の車を探す範囲と同じ式（最高速度の車が止まった前の車で
        速度を変え始める距離）。"""
        return Safety.leader_lookahead()

    @staticmethod
    def coop_start_distance() -> float:
        """協調車両を決め始める、締切の手前で止まる位置までの距離（``RSU._before_coop_start``）。最高速度の車線変更
        車両が、締切の手前で止まるための減速を始める範囲（``hold_region``）に入るまでに、真横にいた協調車両が快適な
        減速で 1 台分の車間（車長 ＋ minGap ＋ 同じ速度で追う車間 ``follow_gap(v, v)``）を作り終えられるように、
        その間に進む距離を足す::

            hold_region() + v·sqrt(2·(VEH_LENGTH + MIN_GAP + follow_gap(v, v)) / COMFORT_DECEL)   （v = max_speed()）

        車間ができあがっている、いちばん遅い開始位置。これより遠くから協調車両を決めると、協調減速がまだ要らないうちから
        続き、近くから決めると、車線変更車両が止まるための減速を始めるまでに車間ができない。"""
        v = Safety.max_speed()
        slot = VEH_LENGTH + MIN_GAP + Safety.follow_gap(v, v)
        return Safety.hold_region() + v * math.sqrt(2 * slot / COMFORT_DECEL)

    @staticmethod
    def is_behind(pos: float, veh_id: str, ref_pos: float, ref_id: str) -> bool:
        """縦位置 ``pos`` の車 ``veh_id`` が、縦位置 ``ref_pos`` の車 ``ref_id`` より後ろか（隣の車線の車どうし。前端で比べる）。

        縦位置がちょうど同じ 2 台（同じ時刻に並んで流入し、同じ速度で走り続けた車など）は、車両 ID の大きい方を後ろとする。
        どちらも相手を前の車とみなすと、2 台そろって下がり続けて横に並んだまま入れなくなるため。協調車両の候補
        （``RSU``）とスロット整列（``Layer2``）が同じ前後を使う。挿入判定は使わない（重なっていれば入れない）。
        """
        return pos < ref_pos or (pos == ref_pos and int(veh_id) > int(ref_id))

    @staticmethod
    def next_lane(req: LCRequest) -> int:
        """次の1段LCの目標車線（current_lane を direction 方向に1つ）。"""
        return req.current_lane + (1 if req.direction == CarAction.CHANGE_LEFT else -1)
