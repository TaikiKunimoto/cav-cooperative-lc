"""調停区間（zone）: 1 列に並んだ edge の連なりと、その上の「区間の座標」。

調停・協調・保持・任意の車線変更・計測は、車の位置を **区間の座標**（区間の車線番号・区間の始まりからの縦位置）で扱う。
SUMO の値（edge・車線番号・edge の中の位置）は、観測の入口（``V2CAV.update_self_observation``）で ``Zone.locate`` が
区間の座標に直し、SUMO へ車線変更を命じるときだけ ``V2CAV.sumo_lane_for`` が実際の車線番号に戻す。

- 区間は edge の並び（``ZoneEdge``）で決まる。区間の車線番号 = その edge の車線番号 + ``lane_offset``。
- 各 edge の始まりの縦位置は道路網から測る（前の edge の始まり ＋ その長さ ＋ つなぎ目の内部レーンの長さ）。
- edge と edge のつなぎ目（交差点の内部レーン）にいる車にも、手前の edge の終わりから続く縦位置を与える。
  内部レーンでは SUMO が車線変更できないので、そこにいるあいだは車線変更を命じない（``ZonePosition.lanes_here`` = 0）。
- edge 1 本の区間（今の 5 環境）は「始まり 0・ずれ 0」で、区間の座標は SUMO の値とまったく同じになる。
- 区間の手前の本線（``Environment.approach``。``APPROACH_RANGE`` が 1 のとき）も同じ座標に載せる。始まりは負で、
  区間の始まり（0）までの距離（その edge の長さ ＋ つなぎ目の内部レーンの長さ）の符号を変えた値。``length``・
  ``is_single_edge``・``first_edge`` は区間だけの値（手前の本線を含まない）で、手前の本線は ``approach`` が持つ。
"""

from typing import TYPE_CHECKING, NamedTuple

import traci
from pydantic import BaseModel, ConfigDict

from utils.traci_wrapper import get_edge_lane_number, get_lane_length, get_lane_max_speed
from v2.constants import APPROACH_RANGE

if TYPE_CHECKING:
    from v2.environment import Environment

# つなぎ目の内部レーンの長さが車線ごとにこれ以上違えば、区間の縦位置が車線で食い違うので止める
_VIA_LENGTH_TOLERANCE = 0.5  # [m]
# 同じ edge の車線の長さの違いの許容（SUMO は同じ edge の車線を同じ長さにする）
_LANE_LENGTH_TOLERANCE = 0.01  # [m]


class ZoneEdge(BaseModel):
    """区間を作る edge の 1 本（環境の定義で与える）。"""

    model_config = ConfigDict(frozen=True)

    edge: str
    lane_offset: int = 0  # 区間の車線番号 = この edge の車線番号 + lane_offset


class ZonePosition(NamedTuple):
    """区間の座標（``Zone.locate`` の結果）。"""

    lane: int  # 区間の車線番号
    pos: float  # 区間の始まりからの縦位置 [m]
    lane_offset: int  # 区間の車線番号 − SUMO の車線番号
    lanes_here: int  # 今いる edge の車線数（つなぎ目の内部レーンでは 0＝車線変更を命じない）


class _EdgeSpan(BaseModel):
    model_config = ConfigDict(frozen=True)

    edge: str
    start: float  # 区間の始まりからこの edge の始まりまで [m]
    length: float
    lane_offset: int
    lanes: int


class Zone(BaseModel):
    """道路網から作った調停区間（実行の開始時に ``build`` で作る）。"""

    model_config = ConfigDict(frozen=True)

    name: str  # 区間の名前（``Environment.mainlane_edge``。edge 1 本の区間では、その edge の ID）
    spans: tuple[_EdgeSpan, ...]  # 区間を作る edge（手前の本線は含まない）
    length: float  # 区間の長さ [m]（手前の本線は含まない）
    lane_count: int  # 区間の車線数（どこかの edge にある区間の車線番号の数）
    approach: _EdgeSpan | None = None  # 区間の手前の本線（始まりは負。``APPROACH_RANGE`` が 1 で、環境が持つとき）
    max_speed: float  # 区間と手前の本線の車線の制限速度の最大 [m/s]（車の最高速度。``Safety.set_max_speed``）
    # つなぎ目の内部レーン ID -> (区間の車線番号, 内部レーンの始まりの区間の縦位置)
    internal: dict[str, tuple[int, float]]

    @property
    def is_single_edge(self) -> bool:
        return len(self.spans) == 1

    @property
    def first_edge(self) -> str:
        return self.spans[0].edge

    @property
    def range_start(self) -> float:
        """路側機の範囲・要求を出せる範囲の始まりの縦位置（手前の本線があればその始まり〔負〕、無ければ 0）。"""
        return self.approach.start if self.approach is not None else 0.0

    @staticmethod
    def in_section(pos: float) -> bool:
        """区間の座標の縦位置 ``pos`` が区間の中（手前の本線とそのつなぎ目ではない）か。"""
        return pos >= 0.0

    @property
    def _all_spans(self) -> tuple[_EdgeSpan, ...]:
        return self.spans if self.approach is None else (self.approach, *self.spans)

    @classmethod
    def build(cls, env: "Environment") -> "Zone":
        """環境の定義の edge の並びと道路網から区間を作り、区間の長さを環境の定義と照合する。"""
        zone_edges = env.zone_edges or (ZoneEdge(edge=env.mainlane_edge),)
        if len(zone_edges) == 1 and zone_edges[0].edge != env.mainlane_edge:
            raise ValueError(
                f"edge 1 本の区間は mainlane_edge と同じ edge にしてください（mainlane_edge={env.mainlane_edge}, "
                f"zone_edges={zone_edges[0].edge}）"
            )
        spans: list[_EdgeSpan] = []
        internal: dict[str, tuple[int, float]] = {}
        start = 0.0
        for i, ze in enumerate(zone_edges):
            if ze.lane_offset < 0:
                raise ValueError(f"lane_offset は 0 以上にしてください（{ze.edge}: 受け取り {ze.lane_offset}）")
            lanes = get_edge_lane_number(ze.edge)
            length = get_lane_length(f"{ze.edge}_0")
            if len(zone_edges) > 1:
                cls._check_lane_lengths(ze.edge, lanes, length)
            spans.append(_EdgeSpan(edge=ze.edge, start=start, length=length, lane_offset=ze.lane_offset, lanes=lanes))
            if i + 1 < len(zone_edges):
                via_length = cls._map_junction(spans[-1], zone_edges[i + 1], internal)
                start = start + length + via_length
        total = spans[-1].start + spans[-1].length
        env.check_measured_length(total)
        lane_count = max(s.lane_offset + s.lanes for s in spans)
        approach = cls._build_approach(env, spans[0], zone_edges[0], internal)
        speed_spans = spans if approach is None else [approach, *spans]
        max_speed = max(get_lane_max_speed(f"{s.edge}_{i}") for s in speed_spans for i in range(s.lanes))
        return cls(
            name=env.mainlane_edge,
            spans=tuple(spans),
            length=total,
            lane_count=lane_count,
            approach=approach,
            max_speed=max_speed,
            internal=internal,
        )

    @classmethod
    def _build_approach(
        cls, env: "Environment", first: _EdgeSpan, first_edge: ZoneEdge, internal: dict[str, tuple[int, float]]
    ) -> _EdgeSpan | None:
        """区間の手前の本線を、始まりが負の span として作り、つなぎ目の内部レーンを ``internal`` に登録する。

        ``APPROACH_RANGE`` が 0、または環境が手前の本線を持たない（``Environment.approach`` が None）ときは None。
        始まりは、つなぎ目の内部レーンの長さを先に測ってから、−(その edge の長さ ＋ つなぎ目の長さ) に決める。
        """
        if APPROACH_RANGE not in (0.0, 1.0):
            raise ValueError(
                f"APPROACH_RANGE は 0（区間だけ）か 1（区間 ＋ 手前の本線）にしてください（受け取り {APPROACH_RANGE}）"
            )
        if APPROACH_RANGE == 0.0 or env.approach is None:
            return None
        if env.zone_edges:
            raise ValueError(
                f"手前の本線は edge 1 本の区間にだけ付けられます（環境 {env.name} の zone_edges: {env.zone_edges}）"
            )
        ze = env.approach
        if ze.lane_offset < 0:
            raise ValueError(f"lane_offset は 0 以上にしてください（{ze.edge}: 受け取り {ze.lane_offset}）")
        lanes = get_edge_lane_number(ze.edge)
        length = get_lane_length(f"{ze.edge}_0")
        cls._check_lane_lengths(ze.edge, lanes, length)
        probe = _EdgeSpan(edge=ze.edge, start=0.0, length=length, lane_offset=ze.lane_offset, lanes=lanes)
        via_length = cls._map_junction(probe, first_edge, {})  # つなぎ目の長さを測る（登録は始まりを決めてから）
        span = probe.model_copy(update={"start": -(length + via_length)})
        cls._map_junction(span, first_edge, internal)
        return span

    @staticmethod
    def _check_lane_lengths(edge: str, lanes: int, length: float) -> None:
        for lane in range(1, lanes):
            other = get_lane_length(f"{edge}_{lane}")
            if abs(other - length) > _LANE_LENGTH_TOLERANCE:
                raise ValueError(
                    f"{edge} の車線の長さが違います（lane0 {length:.2f} m, lane{lane} {other:.2f} m）。"
                    "区間の縦位置が車線で食い違うので、区間に使う edge の車線は同じ長さにしてください"
                )

    @staticmethod
    def _map_junction(span: _EdgeSpan, nxt: ZoneEdge, internal: dict[str, tuple[int, float]]) -> float:
        """``span`` の edge から次の edge へのつなぎ目の内部レーンを ``internal`` に登録し、その長さ（車線の平均）を返す。

        つなぎ目で区間の車線番号が変わる接続（lane_offset の指定の誤り）と、次の edge へ 1 本もつながらないときは止める。
        """
        base = span.start + span.length
        via_lengths: list[float] = []
        for lane in range(span.lanes):
            zone_lane = lane + span.lane_offset
            for link in traci.lane.getLinks(f"{span.edge}_{lane}"):
                approached, via = str(link[0]), str(link[4])
                to_edge, _, to_lane = approached.rpartition("_")
                if to_edge != nxt.edge:
                    continue  # 区間の外へ出る接続（出口など）
                if int(to_lane) + nxt.lane_offset != zone_lane:
                    raise ValueError(
                        f"{span.edge}_{lane}（区間の車線 {zone_lane}）が {approached}（区間の車線 "
                        f"{int(to_lane) + nxt.lane_offset}）へつながっています。zone_edges の lane_offset を確かめてください"
                    )
                via_lengths.append(Zone._register_via(via, approached, zone_lane, base, internal))
        if not via_lengths:
            raise ValueError(f"{span.edge} から次の区間の edge {nxt.edge} へつながる車線がありません")
        if max(via_lengths) - min(via_lengths) > _VIA_LENGTH_TOLERANCE:
            raise ValueError(
                f"{span.edge} → {nxt.edge} のつなぎ目の長さが車線で {min(via_lengths):.2f}〜{max(via_lengths):.2f} m と"
                " 違います。区間の縦位置が車線で食い違うので、つなぎ目をまっすぐにしてください"
            )
        return sum(via_lengths) / len(via_lengths)

    @staticmethod
    def _register_via(
        via: str, approached: str, zone_lane: int, base: float, internal: dict[str, tuple[int, float]]
    ) -> float:
        """内部レーンの並び（交差点の中で分かれていることがある）をたどって登録し、合計の長さを返す。"""
        total = 0.0
        seg = via
        while seg and seg != approached:
            if not seg.startswith(":"):
                raise ValueError(f"つなぎ目の内部レーンをたどって {seg} に着きました（期待 {approached}）")
            internal[seg] = (zone_lane, base + total)
            total += get_lane_length(seg)
            nexts = [str(link[0]) for link in traci.lane.getLinks(seg)]
            seg = nexts[0] if len(nexts) == 1 else ""
            if len(nexts) != 1:
                raise ValueError(f"内部レーン {via} の先が 1 本に決まりません（{nexts}）")
        return total

    def locate(
        self, road: str | None, lane: int | None, lane_pos: float | None, lane_id: str | None
    ) -> ZonePosition | None:
        """SUMO の値を区間の座標に直す。区間の外なら None。

        edge の始まりが区間の始まり（0）のときは位置に何も足さない（edge 1 本の区間で SUMO の値をそのまま返すため）。
        """
        if road is None or lane is None or lane_pos is None:
            return None
        for span in self._all_spans:
            if span.edge == road:
                pos = lane_pos if span.start == 0.0 else span.start + lane_pos
                return ZonePosition(lane + span.lane_offset, pos, span.lane_offset, span.lanes)
        if lane_id is not None and lane_id in self.internal:
            zone_lane, base = self.internal[lane_id]
            return ZonePosition(zone_lane, base + lane_pos, zone_lane - lane, 0)
        return None

    def lane_id_at(self, zone_lane: int, pos: float) -> str:
        """区間の車線 ``zone_lane`` の、縦位置 ``pos`` での SUMO の車線 ID（制限速度を引くのに使う）。

        その位置の edge にその車線が無いときは、その車線がある edge のうち ``pos`` に最も近いものを使う。
        """
        having = [s for s in self._all_spans if 0 <= zone_lane - s.lane_offset < s.lanes]
        if not having:
            raise ValueError(f"区間 {self.name} に車線 {zone_lane} がありません（車線数 {self.lane_count}）")
        span = next((s for s in having if s.start <= pos < s.start + s.length), None)
        if span is None:
            span = min(having, key=lambda s: min(abs(pos - s.start), abs(pos - (s.start + s.length))))
        return f"{span.edge}_{zone_lane - span.lane_offset}"
