"""突発障害物（Obstacle）: 走行中の1台を停止させてブロック車両＝障害物にするシナリオイベント。

形状（Environment）非依存で、どの環境にも ``--obstacle 'lane,pos,time'`` で動的に付与できる。
配置（place）は「位置到達トリガ」: 指定レーンで、OBSTACLE_DECEL で減速すれば pos で止まれる地点に来た最初の車を
障害物にし、減速させて pos で停車させる（lane も pos も指定どおりに再現する。1 step で止めると直後の車が物理的に止まれない）。
配置後は escalate で、障害物より後方・同一レーンの through 車に隣レーンへの回避（必須LC）を動的付与する。

位置は本線 edge（区間）の始端からの距離。区間の終端より先（終端で続く次の edge の車線の上）にも置ける
（``LaneContinuation``）。そのときの回避の締切は区間の終端で、回避操作は停車に向けて減速を始めた時点から付ける
（区間の後ろでは調停しないため、後ろの車を区間の終端の手前で避けさせる）。
"""

from typing import TYPE_CHECKING

from pydantic import BaseModel, ConfigDict
import traci

from utils.traci_wrapper import get_lane_length
from v2.constants import OBSTACLE_DECEL
from v2.lc_request import LCOperation, LCRequest
from v2.zone import Zone

if TYPE_CHECKING:
    from v2.v2_cav import V2CAV


class LaneContinuation(BaseModel):
    """本線 edge の 1 車線が終端で続く次の edge の車線（区間の後ろに障害物を置くときに縦位置の座標を延ばす）。"""

    model_config = ConfigDict(frozen=True)

    edge: str
    lane: int
    length: float  # 次の edge のその車線の長さ [m]
    via_edge: str | None = None  # 終端と次の edge のあいだの接続部（交差点の内部の edge）。無ければ None
    via_length: float = 0.0  # 接続部の長さ [m]

    @classmethod
    def of(cls, edge: str, lane: int) -> "LaneContinuation | None":
        """``edge`` の ``lane`` が終端で続く車線。続かなければ None、続き先が 1 つでなければ ValueError。"""
        links = traci.lane.getLinks(f"{edge}_{lane}")
        if not links:
            return None
        nexts = sorted({(str(link[0]), str(link[4])) for link in links})  # (次の車線, 接続部の車線)
        if len(nexts) != 1:
            raise ValueError(f"{edge}_{lane} の続き先が 1 つではありません（受け取り: {nexts}）")
        next_id, via_id = nexts[0]
        next_edge, next_index = next_id.rsplit("_", 1)
        via_edge = via_id.rsplit("_", 1)[0] if via_id else None
        return cls(
            edge=next_edge,
            lane=int(next_index),
            length=get_lane_length(next_id),
            via_edge=via_edge,
            via_length=get_lane_length(via_id) if via_id else 0.0,
        )

    def offsets(self, section_edge: str, section_length: float) -> dict[str, float]:
        """edge → その始端の区間の座標（本線 edge の始端からの距離）。"""
        out = {section_edge: 0.0, self.edge: section_length + self.via_length}
        if self.via_edge is not None:
            out[self.via_edge] = section_length
        return out


class Obstacle(BaseModel):
    """突発障害物のパラメータと振る舞い（パース・検証・配置・エスカレーション）。"""

    model_config = ConfigDict(frozen=True)

    lane: int  # 障害物を発生させる本線レーン index（0=最下段）
    pos: float  # 障害物の位置 [m]（mainlane_edge 始端からの距離。終端より先なら続きの edge の上）
    appear_time: (
        float  # 突発時刻 [s]（この時刻以降、指定レーンで pos に止まれる地点に来た最初の車を減速させて障害物化）
    )

    @classmethod
    def from_spec(cls, spec: str) -> "Obstacle":
        """``'lane,pos,time'`` をパースする。要素数・数値が不正なら受け取った値つきで ValueError を投げる。"""
        parts = spec.split(",")
        if len(parts) != 3:
            raise ValueError(f"--obstacle は 'lane,pos,time' の3値で指定してください（受け取り: {spec!r}）")
        lane_s, pos_s, time_s = parts
        try:
            return cls(lane=int(lane_s), pos=float(pos_s), appear_time=float(time_s))
        except ValueError as e:
            raise ValueError(f"--obstacle の数値変換に失敗（lane=整数, pos/time=実数）: {spec!r}") from e

    def validate_for(
        self, mainlane_edge: str, num_lanes: int, mainlane_length: float, cont: LaneContinuation | None = None
    ) -> None:
        """環境に対してレーンindex・位置の範囲を検証する。範囲外なら受け取った値つきで ValueError を投げる。

        位置は区間の中（0 < pos < mainlane_length）か、レーンが終端で続くなら続きの車線の上
        （mainlane_length < pos < mainlane_length + 続きの長さ）。
        （メソッド名 validate は pydantic BaseModel の予約と紛れるため validate_for とする）
        """
        if not 0 <= self.lane < num_lanes:
            raise ValueError(
                f"--obstacle のレーン番号が範囲外です（{mainlane_edge} のレーン数={num_lanes}, "
                f"指定可能 0..{num_lanes - 1}, 受け取り: {self.lane}）"
            )
        if 0.0 < self.pos < mainlane_length:
            return
        end = mainlane_length + cont.via_length + cont.length if cont is not None else mainlane_length
        if cont is not None and mainlane_length < self.pos < end:
            return
        beyond = f"、{mainlane_length}..{end}（{cont.edge}_{cont.lane} まで）" if cont else ""
        raise ValueError(
            f"--obstacle の位置が範囲外です（{mainlane_edge} の長さ={mainlane_length}m, "
            f"指定可能 0..{mainlane_length}{beyond}, 受け取り: {self.pos}）"
        )

    def request_from(self, margin: float, zone: Zone) -> float:
        """回避の要求を出し始める縦位置（区間の座標）: 障害物の指定位置の ``margin`` [m] 手前。

        通常の操作の「締切の手前、区間の始まりより手前にならない」とは違い、指定位置から測る（区間の外の障害物でも同じ）。
        区間の手前の本線を範囲に含める（``zone.approach``）ときは、その始まりより手前になる指定を ValueError にする。
        含めないとき（従来）は、区間の始まりに丸める。
        """
        start = self.pos - margin
        if zone.approach is None:
            return max(0.0, start)
        if start < zone.range_start:
            raise ValueError(
                f"回避の要求を出し始める位置 {start:.1f} m（障害物の指定位置 {self.pos} m − マージン {margin} m）が、"
                f"路側機の範囲の始まり {zone.range_start:.1f} m より手前です。障害物の位置かマージンを見直してください"
            )
        return start

    def beyond(self, mainlane_length: float) -> bool:
        """区間の終端より先（続きの edge の上）に置く障害物か。"""
        return self.pos > mainlane_length

    @staticmethod
    def offsets(edge: str, mainlane_length: float, cont: LaneContinuation | None) -> dict[str, float]:
        """障害物の位置を測る edge → その始端の区間の座標（区間の中の障害物は本線 edge だけ）。"""
        return cont.offsets(edge, mainlane_length) if cont is not None else {edge: 0.0}

    @staticmethod
    def section_pos(veh: "V2CAV", offsets: dict[str, float]) -> float | None:
        """車の縦位置を区間の座標（本線 edge の始端から。接続部・続きの edge ではその始端の座標を足す）で返す。"""
        off = offsets.get(veh.road) if veh.road is not None else None
        if veh.lane_pos is None or off is None:
            return None
        return off + veh.lane_pos

    @staticmethod
    def stop_distance(speed: float) -> float:
        """OBSTACLE_DECEL で減速して止まるまでの距離 [m]。"""
        return speed**2 / (2 * OBSTACLE_DECEL)

    def place(
        self,
        active: "list[V2CAV]",
        edge: str,
        watched_id: str | None,
        mainlane_length: float = 0.0,
        cont: LaneContinuation | None = None,
    ) -> tuple[str | None, float | None]:
        """指定レーンで pos に止まれる地点に来た最初の車を減速させ、pos で停車させて障害物にする（位置到達トリガ）。

        2 段階で進む::

            (1) pos の手前で「OBSTACLE_DECEL で減速すれば pos で止まれる」先頭車を 1 台監視し、その地点
                （lane_pos + 停止距離 ≥ pos）に来たら障害物にして減速を始める（調停から外し、車線変更を止める）。
            (2) 止まるまで毎 step 減速させ（非協調の車はここで速度を下げる。提案の車は control_speed の候補が
                同じ減速を入れ、前が詰まっていれば追従の安全側が勝つ）、止まったら停止を固定して配置完了とする。

        回避操作の付与（escalate）は配置完了（停車）から始まる（区間の後ろの障害物は減速の開始から。
        ``escalation_front``）。監視車が手前でレーンを抜けた／退出した場合は選び直す。監視と減速の開始は区間の中の車
        だけで、区間の後ろの障害物になる車も区間の中で減速を始める（その後ろの車は区間の中にいる）。
        戻り値: (監視中の車ID, 停止位置〔区間の座標〕)。停車し終えていなければ停止位置は None。
        """
        by_id = {v.id: v for v in active}
        watched = by_id.get(watched_id) if watched_id is not None else None

        offsets = self.offsets(edge, mainlane_length, cont)
        beyond = cont is not None and self.beyond(mainlane_length)
        # (2) 停車中: 止まったら配置完了。止まるまでは減速させる。区間の後ろの障害物は、区間の終端を越えて止まったら
        # 配置完了（前の車に詰まって区間の中で止まったら、前が空くのを待って指定の位置へ進む。V2CAV.control_speed）
        if watched is not None and watched.is_obstacle and watched.obstacle_stop_pos is not None:
            here = self.section_pos(watched, offsets)
            if watched.speed <= 0.0 and here is not None and (not beyond or here >= mainlane_length):
                watched.make_obstacle()
                print(f"[obstacle] veh={watched.id} edge={watched.road} lane={watched.lane} pos={here:.1f}")
                return watched_id, here
            watched.brake_as_obstacle()
            return watched_id, None

        # 指定 edge・指定レーンを走行中の CAV（障害物化済みは除く）。lane_pos でアクセスするので None は除外
        in_lane = [
            v
            for v in active
            if v.road == edge and v.lane == self.lane and v.lane_pos is not None and not v.is_obstacle
        ]
        in_lane_ids = {v.id for v in in_lane}

        # (1) 監視中の車が pos で止まれる地点に来ていたら、障害物にして減速を始める
        if watched is not None and watched.id in in_lane_ids and watched.lane_pos is not None:
            if watched.lane_pos + self.stop_distance(watched.speed) >= self.pos:
                watched.start_obstacle_stop(self.pos, offsets, creep=beyond)
                watched.brake_as_obstacle()
                print(
                    f"[obstacle] veh={watched.id} starts stopping at pos={watched.lane_pos:.1f}"
                    f" speed={watched.speed:.1f} (stop at {self.pos:.1f})"
                )
                return watched_id, None

        # 監視対象を（再）選定: まだ pos の手前で止まれる車のうち最も前の車。1台もいなければ未選定のまま待機する
        approaching = [
            v for v in in_lane if v.lane_pos is not None and v.lane_pos + self.stop_distance(v.speed) < self.pos
        ]
        if approaching:
            lead = max(approaching, key=lambda v: (v.lane_pos or 0.0, -int(v.id)))
            return lead.id, None
        return None, None

    def escalation_front(
        self,
        active: "list[V2CAV]",
        watched_id: str | None,
        placed_pos: float | None,
        edge: str,
        mainlane_length: float,
        cont: LaneContinuation | None,
    ) -> float | None:
        """回避操作を付ける範囲の前端（区間の座標）。None ならまだ付けない。

        区間の中の障害物は、停車し終えてから障害物の位置まで。区間の後ろの障害物は、停車に向けて減速を始めた step から
        その車の今の位置まで（停車を待つと、後ろの車が回避の締切＝区間の終端を越えて調停の外で止まりうる）。
        """
        if placed_pos is not None:
            return placed_pos
        if not self.beyond(mainlane_length) or watched_id is None:
            return None
        watched = next((v for v in active if v.id == watched_id), None)
        if watched is None or not watched.is_obstacle:
            return None
        return self.section_pos(watched, self.offsets(edge, mainlane_length, cont))

    def escalate(
        self,
        active: "list[V2CAV]",
        edge: str,
        obstacle_pos: float,
        num_lanes: int,
        through_lanes: tuple[int, ...],
        return_deadline: float,
        avoid_from: float,
        return_margin: float,
    ) -> None:
        """障害物より後方・同一レーンの車に、隣レーンへの回避操作（is_avoidance）を append する（through も既存MLC車も）。

        回避先は「最終目的地に近い方向」の隣レーン、不可なら逆側へ一旦退避。本来の目標が無い車（through）と最終目的地が
        障害物レーンの車は、本線へ続くレーン（through_lanes）を優先して選ぶ。元の必須LC操作は上書きせず保持され、
        回避操作（deadline=obstacle_pos）が deadline 最短で先に処理される。回避操作は「障害物を通過したら完了」なので
        退避レーンに保持され、通過後に元の操作が再アクティブになって最終目的地へ復帰する。
        through 車が本線へ続かないレーン（出口車線・加速車線）へしか退避できなかったときは、通過後に本線へ戻る操作
        （is_return、締切＝return_deadline＝本線 edge の終端）を併せて付与する（戻る操作が無いと、退避先のレーンが
        消える環境で終端に取り残される）。毎step呼ばれるため、付与済みの車は skip（重複防止）。

        ``obstacle_pos`` は付ける範囲の前端（``escalation_front``）。区間の後ろの障害物（``beyond``）では、回避の締切を
        区間の終端（return_deadline）にし、操作に ``beyond_section`` を立てる（避ける車線に着いたら達成。
        ``V2CAV.update_deadline_achievement``）。障害物は 1 run に 1 つなので、回避操作を持つ車は付与済みとみなす。

        回避の要求を出し始める位置は ``avoid_from``（``request_from``）。付与は障害物より後方・同一レーンの全車に今すぐ行い、
        その位置を通るまでは要求を出さない。戻る操作は通常の操作と同じく、締切（return_deadline）の ``return_margin`` 手前から。
        """
        beyond = self.beyond(return_deadline)
        deadline = return_deadline if beyond else obstacle_pos
        for veh in active:
            if veh.is_obstacle or veh.road != edge or veh.lane != self.lane or veh.lane_pos is None:
                continue
            if veh.lane_pos >= obstacle_pos:
                continue  # 障害物より前（先）
            if any(op.is_avoidance for op in veh.operations):
                continue  # この障害物の回避操作は付与済み
            avoid_lane = self._avoid_lane(veh, num_lanes, through_lanes)
            if avoid_lane is None:
                continue  # 両隣とも範囲外（＝退避先なし）＝待機
            avoid_op = LCOperation(
                target_lane=avoid_lane,
                deadline_pos=deadline,
                request_from=avoid_from,
                is_avoidance=True,
                beyond_section=beyond,
                blocked_lane=self.lane,
            )
            if LCRequest.in_activation_window(
                edge, veh.road, avoid_lane, deadline, veh.lane, veh.lane_pos, avoid_from
            ):
                # この step の活性化の記録はもう済んでいる。付けたその step のうちに移り終えた車の活性化を、
                # 次の step に付けたときの時刻と位置で記録できるよう残す（V2CAV.update_activation）
                avoid_op.attached_in_window_time = veh.sim_time
                avoid_op.attached_in_window_pos = veh.lane_pos
            veh.operations.append(avoid_op)
            has_goal = any(not op.is_avoidance and not op.is_return for op in veh.operations)
            if not has_goal and avoid_lane not in through_lanes and not any(op.is_return for op in veh.operations):
                back_lane = min(through_lanes, key=lambda lane: (abs(lane - avoid_lane), lane))
                veh.operations.append(
                    LCOperation(
                        target_lane=back_lane,
                        deadline_pos=return_deadline,
                        request_from=LCOperation.request_start(return_deadline, return_margin),
                        is_return=True,
                    )
                )

    def _avoid_lane(self, veh: "V2CAV", num_lanes: int, through_lanes: tuple[int, ...]) -> int | None:
        """障害物レーンからの退避先隣レーン。最終目的地側を優先し、不可なら逆側へ（両隣とも範囲外なら None）。

        レーン index と左右（SUMO 慣習: index 0 が右端、index が増えるほど左。CHANGE_LEFT が index 増加方向）::

            進行方向＝紙面奥
                  左 (CHANGE_LEFT, index+1)
            ┌────────┐
            │ lane N-1 │   index 大 = 左端
            │   ...    │
            │ lane 1   │
            │ lane 0   │   index 0  = 右端（最下段）
            └────────┘
                  右 (CHANGE_RIGHT, index-1)

        したがって  right = lane-1（index 小・右） / left = lane+1（index 大・左）。
        """
        right = self.lane - 1
        left = self.lane + 1
        right_ok = right >= 0
        left_ok = left < num_lanes
        # 最終目的地 = 本来の目標（非回避・非復帰）操作のうち最も deadline が遠い target_lane（無ければ through 車）
        goals = [op for op in veh.operations if not op.is_avoidance and not op.is_return]
        final_target = max(goals, key=lambda op: op.deadline_pos).target_lane if goals else None
        if final_target is not None and final_target > self.lane:
            prefer, prefer_ok, other, other_ok = left, left_ok, right, right_ok  # 目的地が左（上）
        elif final_target is not None and final_target < self.lane:
            prefer, prefer_ok, other, other_ok = right, right_ok, left, left_ok  # 目的地が右（下）
        else:
            # through 車 or 最終目的地＝障害物レーン: 本線へ続くレーンを優先。候補が 2 つなら id 偶奇、1 つならそちら
            candidates = [lane for lane, ok in ((right, right_ok), (left, left_ok)) if ok]
            preferred = [lane for lane in candidates if lane in through_lanes] or candidates
            if not preferred:
                return None
            if len(preferred) == 1:
                return preferred[0]
            return preferred[0] if int(veh.id) % 2 == 0 else preferred[1]
        if prefer_ok:
            return prefer
        return other if other_ok else None  # 本来の方向が不可なら逆側へ一旦退避
