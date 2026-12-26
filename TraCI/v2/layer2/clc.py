"""車両の操作の式を、協調車線変更戦略 CLC（Zheng, Ran, Qu, Zhang, Lin: Cooperative Lane Changing Strategies to Improve
Traffic Operation and Safety Nearby Freeway Off-Ramps in a Connected and Automated Vehicles Environment, IEEE T-ITS 21(11),
pp.4605–4614, 2020）に合わせた版（``CLC_MOTION`` = 1 のときだけ使う。既定は ``safety.py`` の 1 本の安全車間距離から作る式）。

調停（優先度・占有印・譲歩の伝播・割当の周期）と要求の枠組み（活性化・締切・協調車両を決め始める位置）は既定と同じで、
置き換えるのは車の操作の式だけ:

- 追従: IDM。a = a_max·[1 − (v/v_ref)^δ − (s*/s)²]、s* = s0 + max(0, T·v + v·Δv/(2√(a_max·b)))。
  s はバンパーの間の車間（前の車の後端から自分の前端まで）、v_ref は車線の制限速度。
- 車線変更してよいか: MOBIL の安全の判定。車線変更のあとの車線変更車両と新しい後ろの車の IDM の加速度
  （時間車頭は車線変更の間の値）が −b_safe 以上。各車の位置と速度は、今の加速度で 1 step 先へ進めた値で数える。
- 協調車両の動き: 1 step 先に、車線変更車両の後端から s0 ＋ 自分の速度 × T_m 後ろに着く加速度 a_c を
  解き、快適な減速 b・最大加速度 a_max で挟む（ふだんの IDM の加速度とは、速度の候補の最小で比べる）。
- 車線変更の間と直後の時間車頭: 車線変更車両と新しい後ろの車は T_m = 車線変更の間の値から始め、
  T_m(t + Δt) = T_m(t) + (T − T_m(t))·Δt/T_L でふだんの値へ戻す。
- 車線変更のあと CLC_LC_INTERVAL のあいだは次の車線変更をしない。
"""

import math

from v2.constants import (
    CLC_ACCEL,
    CLC_DECEL,
    CLC_DELTA,
    CLC_LC_HEADWAY,
    CLC_LC_INTERVAL,
    CLC_LOOKAHEAD,
    CLC_MIN_GAP,
    CLC_MOTION,
    CLC_RELAX_TIME,
    CLC_SAFE_DECEL,
    CLC_TIME_HEADWAY,
    MIN_GAP,
    TIME_STEP,
    VEH_LENGTH,
)

if CLC_MOTION not in (0.0, 1.0):
    raise ValueError(f"CLC_MOTION は 0 か 1 にしてください（受け取り {CLC_MOTION}）")
if CLC_MOTION > 0:
    for _name, _value in (
        ("CLC_TIME_HEADWAY", CLC_TIME_HEADWAY),
        ("CLC_LC_HEADWAY", CLC_LC_HEADWAY),
        ("CLC_ACCEL", CLC_ACCEL),
        ("CLC_DECEL", CLC_DECEL),
        ("CLC_MIN_GAP", CLC_MIN_GAP),
        ("CLC_SAFE_DECEL", CLC_SAFE_DECEL),
        ("CLC_LOOKAHEAD", CLC_LOOKAHEAD),
    ):
        if not _value > 0:
            raise ValueError(f"{_name} は 0 より大きくしてください（受け取り {_value}）")


class Clc:
    """CLC の式（状態を持たない静的ロジック）。"""

    @staticmethod
    def enabled() -> bool:
        """CLC の式で動かすか（``CLC_MOTION`` = 1）。"""
        return CLC_MOTION > 0

    @staticmethod
    def sumo_min_gap() -> float:
        """車に置く最小車間距離（SUMO の minGap）。CLC の式では IDM の s0、既定では MIN_GAP。getLeader・getNeighbors の
        距離はこの値を引いた車間で返る。"""
        return CLC_MIN_GAP if Clc.enabled() else MIN_GAP

    @staticmethod
    def lookahead() -> float:
        """前の車を探す範囲（CLC の通信の範囲）。"""
        return CLC_LOOKAHEAD

    @staticmethod
    def desired_gap(v: float, dv: float, headway: float) -> float:
        """IDM の望む車間 s* = s0 + max(0, T·v + v·Δv/(2√(a_max·b)))（Δv は自分の速度 − 前の車の速度）。"""
        return CLC_MIN_GAP + max(0.0, headway * v + v * dv / (2 * math.sqrt(CLC_ACCEL * CLC_DECEL)))

    @staticmethod
    def idm_accel(v: float, v_ref: float, gap: float | None, v_front: float, headway: float) -> float:
        """IDM の加速度。gap はバンパーの間の車間（None なら前の車なし）。車間が 0 以下なら −inf（呼ぶ側が減速の上限で切る）。"""
        free = 1.0 - (v / v_ref) ** CLC_DELTA if v_ref > 0 else -math.inf
        if gap is None:
            return CLC_ACCEL * free
        if gap <= 0:
            return -math.inf
        return CLC_ACCEL * (free - (Clc.desired_gap(v, v - v_front, headway) / gap) ** 2)

    @staticmethod
    def next_speed(v: float, accel: float) -> float:
        """加速度 accel で 1 step 進んだ速度（0 未満にしない。−inf なら 0）。"""
        return 0.0 if accel == -math.inf else max(0.0, v + accel * TIME_STEP)

    @staticmethod
    def safe_after_change(
        gap: float, v_back: float, a_back: float, v_front: float, a_front: float, v_ref: float
    ) -> bool:
        """車線変更のあと、後ろの車（速度 v_back・加速度 a_back）が前の車（v_front・a_front）に付いたときの IDM の加速度が
        −CLC_SAFE_DECEL 以上か。2 台とも今の加速度で 1 step 先へ進めた位置と速度で数える（gap は今のバンパーの間の車間）。
        時間車頭は車線変更の間の値 CLC_LC_HEADWAY。"""
        dt = TIME_STEP
        gap_next = gap + (v_front - v_back) * dt + 0.5 * (a_front - a_back) * dt * dt
        v_back_next = max(0.0, v_back + a_back * dt)
        v_front_next = max(0.0, v_front + a_front * dt)
        if gap_next <= 0:
            return False
        return Clc.idm_accel(v_back_next, v_ref, gap_next, v_front_next, CLC_LC_HEADWAY) >= -CLC_SAFE_DECEL

    @staticmethod
    def coop_accel(x_coop: float, v_coop: float, x_lc: float, v_lc: float, a_lc: float) -> float:
        """協調車両の加速度（下の a_c を CLC_DECEL・CLC_ACCEL で挟んだもの）。

        x は前端の縦位置。1 step 先の車線変更車両の前端 X_D(t+Δt) = x_lc + v_lc·Δt + ½·a_lc·Δt² から、車長と s0 と
        「協調車両の 1 step 先の速度 × T_m」だけ後ろに、協調車両の前端が 1 step 先に着く加速度::

            a_c = (X_D(t+Δt) − L − s0 − x_coop − v_coop·Δt − v_coop·T_m) / (½·Δt² + T_m·Δt)   （T_m = CLC_LC_HEADWAY）

        ふだんの IDM の加速度（a_normal）との最小は、速度の候補の最小（``SpeedArbiter``）がとる。
        """
        dt, t_m = TIME_STEP, CLC_LC_HEADWAY
        x_lc_next = x_lc + v_lc * dt + 0.5 * a_lc * dt * dt
        a_c = (x_lc_next - VEH_LENGTH - CLC_MIN_GAP - x_coop - v_coop * dt - v_coop * t_m) / (0.5 * dt * dt + t_m * dt)
        return min(max(a_c, -CLC_DECEL), CLC_ACCEL)

    @staticmethod
    def headway(relax_since: float | None, now: float) -> float:
        """時間車頭。車線変更した・入られた（relax_since に時刻がある）車は、その次の step を CLC_LC_HEADWAY として
        T_m(t + Δt) = T_m(t) + (CLC_TIME_HEADWAY − T_m(t))·Δt/CLC_RELAX_TIME で戻す（step ごとの漸化式を閉じた形で書いたもの）。"""
        if relax_since is None or CLC_RELAX_TIME <= 0:
            return CLC_TIME_HEADWAY
        steps = max(0, round((now - relax_since) / TIME_STEP) - 1)
        keep = (1.0 - TIME_STEP / CLC_RELAX_TIME) ** steps
        return CLC_TIME_HEADWAY - (CLC_TIME_HEADWAY - CLC_LC_HEADWAY) * keep

    @staticmethod
    def can_change_again(last_change: float | None, now: float) -> bool:
        """前の車線変更（指令した時刻 last_change。次の step に移り終わる）から CLC_LC_INTERVAL たったか。"""
        return last_change is None or now >= last_change + TIME_STEP + CLC_LC_INTERVAL - 1e-9

    @staticmethod
    def stop_distance(v: float) -> float:
        """止まった前の車（締切の手前の止まる位置を含む）に近づく車が、速度 v から下げ始める車間の目安: IDM の望む車間
        s*(v, Δv = v)。合流の加速の判定（``LCRequest.accelerating_to_merge``）に使う。"""
        return Clc.desired_gap(v, v, CLC_TIME_HEADWAY)
