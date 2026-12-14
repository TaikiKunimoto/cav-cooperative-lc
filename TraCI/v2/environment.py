"""シミュレーション環境（シナリオ）の定義。

環境＝形状（何が起きるか・net が決める固定構造）。負荷・規模（どれだけ）はパラメータ（総流入 Q・必須LC比率 f）。
評価環境_パターン網羅.md §4「環境＝形状／パラメータ＝負荷・規模」。コア調停（EDF/2フェーズ/Layer2）は
環境非依存で、各車は ``(target_lane, deadline_pos)`` だけを持つ（route 名 r_exit/r_pass には依存しない）。

道路網（net）は ``config/v2/build_networks.py`` が長さ・速度・車線幅をまとめて作る。区間長（``mainlane_length``）と
締切は、その道路網の区間の長さとちょうど一致させる（実行開始時に ``check_measured_length`` で照合する）。
新しい環境は build_networks.py に形を足し、rou を用意して Environment を 1 つ追加し ENVIRONMENTS に登録する。
"""

from typing import NamedTuple

from pydantic import BaseModel, ConfigDict, Field

from v2.constants import ACTIVATION_MARGIN
from v2.zone import ZoneEdge


class Group(BaseModel):
    """車両グループ。必須LC車は target_lane/deadline_pos を持ち、through 車（必須LCなし）は None。"""

    model_config = ConfigDict(frozen=True)

    name: str
    route: str  # SUMO ルート id（net を通すための経路。機構は参照しない）
    weight: float  # グループ内分の重み（同種グループ間で流入を内分するのに使う）
    target_lane: int | None = None  # 必須LC の目標レーン（None=必須LCなし）
    deadline_pos: float | None = None  # 締切位置（target_lane != None のとき必須）
    depart_edge: str | None = None  # 投入 edge（None=本線 mainlane_edge）
    depart_lanes: tuple[int, ...] | None = None  # 投入レーン候補（None=投入edgeの全レーン）


class GroupRate(NamedTuple):
    """グループと、その展開後の流入量のペア（group_rates の結果）。``for group, rate in ...`` のタプル展開も可。"""

    group: Group
    rate: float  # 流入量 [veh/h]


class Environment(BaseModel):
    """1シナリオの固定構造。負荷（総流入 Q・必須LC比率 f）は実行時パラメータで与える。"""

    model_config = ConfigDict(frozen=True)

    name: str
    sumocfg: str  # config パス（cwd=TraCI からの相対）
    # 調停区間の名前（pos・締切の基準・lane_members のキー）。edge 1 本の区間（zone_edges を空にする）では、その edge の ID
    mainlane_edge: str
    mainlane_length: float  # 区間の長さ（道路網から測った長さと実行開始時に照合する）
    # 区間を作る edge の並び（v2/zone.py）。空なら mainlane_edge の 1 本。複数の edge の区間では、締切・目標車線・縦位置は
    # すべて区間の座標（区間の車線番号・区間の始まりからの縦位置）で与える
    zone_edges: tuple[ZoneEdge, ...] = ()
    # 区間の手前の本線（``APPROACH_RANGE`` が 1 のとき、路側機の範囲と要求を出せる範囲に含める。v2/zone.py）。区間の車線番号 =
    # その edge の車線番号 + lane_offset。None なら手前の本線は使わない（実在の JCT は区間の手前で本線とランプが別々の edge）。
    # zone_edges（路側機の位置を決める区間の形）には含めない
    approach: ZoneEdge | None = None
    # この環境だけで使う定数の上書き（v2/constants.py の名前 → 値）。起動時に --set より先に適用し、--set が優先する。
    # 速度に合わせて決まる保持の距離 HOLD_MARGIN（最高速度から HOLD_DECEL で止まれる距離）のように、環境の形で値が
    # 決まるものだけに使う
    constants: dict[str, float] = Field(default_factory=dict)
    groups: tuple[Group, ...]
    # 本線 edge のうち終端で本線へ続くレーン（through 車が走り続けてよいレーン）。突発障害物の回避先の選択と、
    # 回避後に本線へ戻る操作の目標に使う（出口車線・加速車線は含めない）
    through_lanes: tuple[int, ...]
    # 区間に入った時点で要求を出すか（合流・織り込み。区間に入った車は自分の行き先と車線が分かっている）。
    # False なら締切の ACTIVATION_MARGIN 手前から要求を出す（分流・封鎖）
    request_at_entry: bool = False
    # 本線 edge のうち合流ランプから続く車線（merge の加速車線、weave・weave2 の補助車線）。ここから本線へ移る要求車は、
    # 合流の速度 MERGE_SPEED まで加速してから移る（LCRequest.accelerating_to_merge）
    ramp_lanes: tuple[int, ...] = ()

    def default_activation_margin(self) -> float:
        """要求を出し始める位置（締切の何 m 手前か）の既定値。区間に入った時点なら区間長（＝締切）を返す。"""
        return self.mainlane_length if self.request_at_entry else ACTIVATION_MARGIN

    def check_measured_length(self, actual_length: float) -> None:
        """道路網の区間（本線 edge）の実長が ``mainlane_length`` と一致するかを確かめる（実行開始時）。

        道路網は build_networks.py が区間長ちょうどで作るので、ずれていれば道路網と環境の定義の片方だけを
        直したことになる。そのまま走らせると締切の位置が道路網と食い違うので止める。
        """
        if abs(actual_length - self.mainlane_length) > 0.01:
            raise ValueError(
                f"本線 {self.mainlane_edge} の実長 {actual_length:.2f} m が環境の定義 {self.mainlane_length:.2f} m と"
                " 違います。config/v2/build_networks.py と TraCI/v2/environment.py の区間長をそろえてください"
            )

    def group_rates(self, total_inflow: float, mlc_ratio: float) -> list[GroupRate]:
        """総流入 Q と必須LC比率 f を、グループ別の流入量[veh/h]に展開する（グループ定義順を保持）。

        必須LC車（target_lane!=None）を全体の f、through 車を (1−f) とし、同種グループ間は weight で内分する。
        単一要素環境（through+必須LC1種）なら f がそのまま必須LC比率になる。必須LCグループが無い環境
        （straight 等。障害物は --obstacle で動的付与）では f を無視し全車を through にする。
        """
        has_mlc = any(g.target_lane is not None for g in self.groups)
        f = mlc_ratio if has_mlc else 0.0
        mlc_weight = sum(g.weight for g in self.groups if g.target_lane is not None) or 1.0
        through_weight = sum(g.weight for g in self.groups if g.target_lane is None) or 1.0
        rates: list[GroupRate] = []
        for g in self.groups:
            if g.target_lane is not None:
                rates.append(GroupRate(g, total_inflow * f * (g.weight / mlc_weight)))
            else:
                rates.append(GroupRate(g, total_inflow * (1.0 - f) * (g.weight / through_weight)))
        return rates


# 5 環境の道路網は config/v2/build_networks.py が作る。共通: 車線幅 3.5 m、本線 100 km/h、合流ランプ 40 km/h（合流車は加速車線で
# 合流の速度 65 km/h まで加速してから本線へ移る）、出口ランプは本線と同じ速度（評価区間の外）、区間の手前の本線 500 m・
# 合流ランプ 300 m、区間の後ろ 200 m（封鎖付き直線は区間の中に封鎖の後ろ 200 m を含め、区間の後ろの道路は無い）。
# 区間長（mainlane_length）と締切は道路網の区間の長さとちょうど同じ値にする。

# --- 環境① S-D 単一分流: 手前の本線（3 車線、500 m）に続く区間（500 m）の終わり DivergeStart で lane0 が出口（ExitRamp）と
# 本線に分かれる。出口へ行く車は締切（分岐点）の ACTIVATION_MARGIN 手前（＝区間の入口）から右端 lane0 へ必須LC＝調停の本体。
# through と lane1,2 は MainLane へ ---
DIVERGE = Environment(
    name="diverge",
    sumocfg="../config/v2/diverge/diverge.sumocfg",
    mainlane_edge="DivergeZone",  # 本線3車線の調停区間（lane0=右端=出口側。DivergeStart で lane0→ExitRamp 分岐）
    mainlane_length=500.0,  # DivergeStart（lane0 がオフランプ車線へ分岐する位置）＝ 締切
    through_lanes=(0, 1, 2),  # lane0 も MainLane へ続く（ExitRamp への分岐と並列）
    approach=ZoneEdge(edge="MainApproach"),  # 3 車線が区間の車線 0〜2 へそのまま続く
    groups=(
        # 直進（必須LCなし）。本線3車線（MainApproach → DivergeZone → MainLane）
        Group(name="through", route="r_pass", weight=1.0, depart_edge="MainApproach"),
        # 分流（本線右端 lane0 へ必須LC＝調停、締切=DivergeStart）→ lane0 から ExitRamp(オフランプ車線)へ抜け出口
        Group(
            name="exiting", route="r_exit", weight=1.0, target_lane=0, deadline_pos=500.0, depart_edge="MainApproach"
        ),
    ),
)

# --- 環境② S-M 単一合流: 本線 2 車線と合流ランプ（40 km/h）が MergeNode で連結し、ランプの車線が加速車線（MergeZone lane0、
# 240 m＝本線 100 km/h の標準値、テーパを含む）になり、AccelEnd で無くなる。合流車は加速車線から本線 lane1 へ必須LC ---
MERGE = Environment(
    name="merge",
    sumocfg="../config/v2/merge/merge.sumocfg",
    mainlane_edge="MergeZone",  # 加速車線を含む3車線の連結区間（調停対象）
    mainlane_length=240.0,  # 加速車線(MergeZone lane0)が無くなる位置 ＝ 締切
    through_lanes=(1, 2),
    approach=ZoneEdge(
        edge="MainApproach", lane_offset=1
    ),  # 2 車線が区間の車線 1・2 へ続く（車線 0 は加速車線で手前に無い）
    request_at_entry=True,
    ramp_lanes=(0,),
    groups=(
        # 直進（必須LCなし）。本線2車線（MainApproach lane0/1 → MergeZone lane1/2）
        Group(name="through", route="r_main", weight=1.0, depart_edge="MainApproach"),
        # 合流（合流ランプ OnRamp → 加速車線 MergeZone lane0 → 目標 lane1 へ必須LC、締切=加速車線端）
        Group(name="merging", route="r_ramp", weight=1.0, target_lane=1, deadline_pos=240.0, depart_edge="OnRamp"),
    ),
)

# --- 環境③ 素地 = 手前の本線（3 車線、500 m）に続く直進3車線（straight, 700 m）。障害物Bは --obstacle で動的に発生させる
# （突発タイミング＝パラメータ）。評価では lane1・500 m・60 s（区間の入口＝封鎖の ACTIVATION_MARGIN 手前から回避の要求が
# 出て、封鎖の後ろに 200 m 残る）---
# 例: `--env straight --obstacle 1,500,60`（Lane1・pos500・t60 で停止車両を発生）
STRAIGHT = Environment(
    name="straight",
    sumocfg="../config/v2/straight/straight.sumocfg",
    mainlane_edge="Road",
    mainlane_length=700.0,
    through_lanes=(0, 1, 2),
    approach=ZoneEdge(edge="MainApproach"),  # 3 車線が区間の車線 0〜2 へそのまま続く
    # 全車 through（必須LCは障害物で動的付与）。本線3車線（MainApproach → Road）
    groups=(Group(name="through", route="r_main", weight=1.0, depart_edge="MainApproach"),),
)

# --- 環境⑤ MD-2 両側織込み（上下対称, 4車線コア 1:2:1、610 m）。WeaveStart で上下2本の合流ランプが連結し
# （OnRampBottom→補助車線 lane0(下) / OnRampTop→補助車線 lane3(上)）、WeaveEnd で上下2本の出口ランプへ分かれる
# （lane0(下)→OffRampBottom / lane3(上)→OffRampTop）。本線2車線は中央 lane1,2。合流車は外側 lane0/lane3 から
# 本線 lane1/lane2 へ、出口へ行く車は本線から外側 lane0/lane3 へ、対角の車は lane0↔lane3 へ必須LC。
# 要求を出す 6 グループは同じ重み ---
WEAVE2 = Environment(
    name="weave2",
    sumocfg="../config/v2/weave2/weave2.sumocfg",
    mainlane_edge="WeaveZone",  # 補助車線を含む4車線の織込みゾーン（調停対象, 1:2:1）
    mainlane_length=610.0,  # 補助車線が出口へ抜ける位置＝締切
    through_lanes=(1, 2),
    approach=ZoneEdge(
        edge="MainApproach", lane_offset=1
    ),  # 2 車線が区間の車線 1・2 へ続く（車線 0・3 は補助車線で手前に無い）
    request_at_entry=True,
    ramp_lanes=(0, 3),
    groups=(
        # 直進（必須LCなし）。本線2車線（MainApproach → WeaveZone lane1/2 → MainLane）
        Group(name="through", route="r_main", weight=1.0, depart_edge="MainApproach"),
        # 合流(下): OnRampBottom → 補助車線 lane0 → 目標 lane1 へ必須LC（下から上）
        Group(
            name="merging_bottom",
            route="r_ramp_b",
            weight=1.0,
            target_lane=1,
            deadline_pos=610.0,
            depart_edge="OnRampBottom",
        ),
        # 合流(上): OnRampTop → 補助車線 lane3 → 目標 lane2 へ必須LC（上から下, 合流下と上下対称）
        Group(
            name="merging_top",
            route="r_ramp_t",
            weight=1.0,
            target_lane=2,
            deadline_pos=610.0,
            depart_edge="OnRampTop",
        ),
        # 分流(下): 本線 → 補助車線 lane0 へ必須LC → OffRampBottom（合流と逆向き＝織込み）
        Group(
            name="diverging_bottom",
            route="r_exit_b",
            weight=1.0,
            target_lane=0,
            deadline_pos=610.0,
            depart_edge="MainApproach",
        ),
        # 分流(上): 本線 → 補助車線 lane3 へ必須LC → OffRampTop（分流下と上下対称）
        Group(
            name="diverging_top",
            route="r_exit_t",
            weight=1.0,
            target_lane=3,
            deadline_pos=610.0,
            depart_edge="MainApproach",
        ),
        # 対角(下→上): OnRampBottom(lane0) → 対角 lane3 へ3車線必須LC → OffRampTop
        Group(
            name="crossing_bt",
            route="r_cross_bt",
            weight=1.0,
            target_lane=3,
            deadline_pos=610.0,
            depart_edge="OnRampBottom",
        ),
        # 対角(上→下): OnRampTop(lane3) → 対角 lane0 へ3車線必須LC → OffRampBottom（対角下→上と上下対称）
        Group(
            name="crossing_tb",
            route="r_cross_tb",
            weight=1.0,
            target_lane=0,
            deadline_pos=610.0,
            depart_edge="OnRampTop",
        ),
    ),
)

# --- 環境④ MD-1f 一側織込み: 本線 2 車線と合流ランプ（40 km/h）が WeaveStart で連結し、ランプの車線が補助車線
# （WeaveZone lane0）になる。織込み区間（WeaveZone 3 車線、275 m＝ランプの接続端間の距離の標準値、本線 96〜113 km/h）の
# 補助車線で、合流車（OnRamp→lane0→本線 lane1、上へ）と出口へ行く車（本線→lane0→出口、下へ）が逆向きに交差する。
# 補助車線は WeaveEnd で出口ランプ（ExitRamp）へ抜ける ---
WEAVE = Environment(
    name="weave",
    sumocfg="../config/v2/weave/weave.sumocfg",
    mainlane_edge="WeaveZone",  # 補助車線を含む3車線の織込み区間（調停対象）
    mainlane_length=275.0,  # 補助車線(WeaveZone lane0)が出口へ抜ける位置 ＝ 締切
    through_lanes=(1, 2),
    approach=ZoneEdge(
        edge="MainApproach", lane_offset=1
    ),  # 2 車線が区間の車線 1・2 へ続く（車線 0 は補助車線で手前に無い）
    request_at_entry=True,
    ramp_lanes=(0,),
    groups=(
        # 直進（必須LCなし）。本線2車線（MainApproach → WeaveZone lane1/2 → MainLane）
        Group(name="through", route="r_main", weight=1.0, depart_edge="MainApproach"),
        # 合流（オンランプ → 補助車線 WeaveZone lane0 → 本線 lane1 へ上がる）
        Group(name="merging", route="r_ramp", weight=1.0, target_lane=1, deadline_pos=275.0, depart_edge="OnRamp"),
        # 分流（本線 → 補助車線 WeaveZone lane0 へ降りる → 出口）。合流と逆向きに補助車線で交差＝織込み
        Group(
            name="diverging", route="r_exit", weight=1.0, target_lane=0, deadline_pos=275.0, depart_edge="MainApproach"
        ),
    ),
)

# --- 実在の JCT（首都高）。道路網は OpenStreetMap から作った（config/v2/<env>/NOTICE.md。Map data © OpenStreetMap contributors,
# ODbL 1.0）。左側通行（lane 0 = 左端）、制限速度 60 km/h。3 か所とも区間に入った時点で要求を出す。合流の加速（ramp_lanes）は
# 使わない（合流の速度 MERGE_SPEED が制限速度より速い）。保持の距離 HOLD_MARGIN は、5 環境と同じく「最高速度から HOLD_DECEL で
# 止まれる距離」を制限速度に当てはめた値 16.67²/(2·2.5)≈55.6 m を切り上げる。区間長と締切は道路網から測った長さ ---
_JCT_CONSTANTS = {"HOLD_MARGIN": 56.0}

# 箱崎 JCT（6号向島線 下り）: C1 内回りからのランプ（2 車線、40 km/h）が左、C1 外回りからの本線（2 車線）が右で並んで 4 車線の区間
# HZ_Zone（153.52 m）になり、区間の終わりで lane0 → 9号（左の分岐）、lane1・2 → 6号、lane3 → 9号（右の分岐）に分かれる。
# 合流点の手前でランプが本線と並走する部分は別の edge なので、そこでは車線を移れない。
# 行き先は来た側の 2 車線の中で決まる（首都高の案内）: ランプ側は lane0 = 9号・lane1 = 6号、本線側は lane2 = 6号・lane3 = 9号。
# 必須LC は来た側の 2 車線の中の 1 回。入る車線ごとにグループを分け、もう行き先の車線にいる車は必須LC を持たない ---
_HZ_LENGTH = 153.52
# 行き先 9号のグループ（ランプ側の左・本線側の右）の重み。令和 3 年度道路交通センサスの区間交通量から，分岐の前（65,343 台/日）
# と分岐の後の 6号（50,492 台/日）の差を 9号へ分かれる台数として，6号 : 9号 ≈ 77 : 23（時間帯でも 75〜77 : 23〜25）。
# 0.3 にすると，through・必須LC のどちらでも 9号の割合が 0.6 / 2.6 ≈ 23%（入る道の比 50 : 50 は変えない）
_HZ_W9 = 0.3
HAKOZAKI = Environment(
    name="hakozaki",
    sumocfg="../config/v2/hakozaki/hakozaki.sumocfg",
    mainlane_edge="HZ_Zone",
    mainlane_length=_HZ_LENGTH,
    through_lanes=(1, 2),  # 6号向島線へ続く車線
    request_at_entry=True,
    constants=_JCT_CONSTANTS,
    groups=(
        # 必須LC なし（入った車線が行き先の車線）
        Group(name="inner_9", route="HZ_Inner_to_9L", weight=_HZ_W9, depart_edge="HZ_InnerRamp", depart_lanes=(0,)),
        Group(name="inner_6", route="HZ_Inner_to_6", weight=1.0, depart_edge="HZ_InnerRamp", depart_lanes=(1,)),
        Group(name="outer_6", route="HZ_Outer_to_6", weight=1.0, depart_edge="HZ_OuterMain", depart_lanes=(0,)),
        Group(name="outer_9", route="HZ_Outer_to_9R", weight=_HZ_W9, depart_edge="HZ_OuterMain", depart_lanes=(1,)),
        # 必須LC（来た側の 2 車線の中で 1 回）
        Group(
            name="inner_to_6",
            route="HZ_Inner_to_6",
            weight=1.0,
            target_lane=1,
            deadline_pos=_HZ_LENGTH,
            depart_edge="HZ_InnerRamp",
            depart_lanes=(0,),
        ),
        Group(
            name="inner_to_9",
            route="HZ_Inner_to_9L",
            weight=_HZ_W9,
            target_lane=0,
            deadline_pos=_HZ_LENGTH,
            depart_edge="HZ_InnerRamp",
            depart_lanes=(1,),
        ),
        Group(
            name="outer_to_9",
            route="HZ_Outer_to_9R",
            weight=_HZ_W9,
            target_lane=3,
            deadline_pos=_HZ_LENGTH,
            depart_edge="HZ_OuterMain",
            depart_lanes=(0,),
        ),
        Group(
            name="outer_to_6",
            route="HZ_Outer_to_6",
            weight=1.0,
            target_lane=2,
            deadline_pos=_HZ_LENGTH,
            depart_edge="HZ_OuterMain",
            depart_lanes=(1,),
        ),
    ),
)

# 板橋 JCT〜熊野町 JCT（C2 内回り・5号池袋線 上り）: C2 内回り（2 車線）が左、5号上り（2 車線）が右で合流して 4 車線の区間
# IK_Zone（529.50 m）になり、区間の終わりで lane0・1 → 5号上り（都心方面）、lane2・3 → C2 内回り（山手トンネル方面）に分かれる。
# 行き先を変えない C2 と 5号の車が互いに 2 車線を横切る（交差の形）。必須LC の目標は行き先の 2 車線のうち近い方 ---
_IK_LENGTH = 529.50
ITABASHI = Environment(
    name="itabashi",
    sumocfg="../config/v2/itabashi/itabashi.sumocfg",
    mainlane_edge="IK_Zone",
    mainlane_length=_IK_LENGTH,
    through_lanes=(0, 1, 2, 3),  # 分岐の両側とも本線
    request_at_entry=True,
    constants=_JCT_CONSTANTS,
    groups=(
        Group(name="c2_to_rt5", route="IK_C2_to_Rt5", weight=1.0, depart_edge="IK_C2In"),
        Group(name="rt5_to_c2", route="IK_Rt5_to_C2", weight=1.0, depart_edge="IK_Rt5In"),
        # C2 → C2（lane0・1 → lane2 へ 1〜2 回）、5号 → 5号（lane2・3 → lane1 へ 1〜2 回）
        Group(
            name="c2_to_c2",
            route="IK_C2_to_C2",
            weight=1.0,
            target_lane=2,
            deadline_pos=_IK_LENGTH,
            depart_edge="IK_C2In",
        ),
        Group(
            name="rt5_to_rt5",
            route="IK_Rt5_to_Rt5",
            weight=1.0,
            target_lane=1,
            deadline_pos=_IK_LENGTH,
            depart_edge="IK_Rt5In",
        ),
    ),
)

# 堀切 JCT〜小菅 JCT（C2 内回り、小菅出口を含む）: 6号向島線（2 車線）が左、C2 内回り（2 車線）が右で合流して 4 車線になり、
# その先で右に小菅出口の減速車線が加わり、小菅 JCT で lane0・1 → C2 内回り（江北 JCT 方面）、lane2・3 → 6号三郷線に分かれる。
# 区間は 3 本の edge の連なり: KH_ZoneA1（4 車線）→ KH_ZoneA2（5 車線。lane 4 が減速車線で、その終わりで小菅出口へ分かれる）
# → KH_ZoneB（4 車線）。減速車線は上流からつながらず、lane 3 から移って入る（KH_ZoneA1 にいるあいだは移れない）。
# 行き先を変えない 6号と C2 の車が互いに 2 車線を横切る（交差の形）。小菅出口へ行く車の締切は KH_ZoneA2 の終わり ---
_KH_LENGTH = 579.35  # KH_ZoneA1 134.92 ＋ つなぎ目 8.0 ＋ KH_ZoneA2 104.74 ＋ つなぎ目 3.0 ＋ KH_ZoneB 328.69
_KH_EXIT = 247.66  # KH_ZoneA2 の終わり（小菅出口の分岐）
# 小菅出口へ行くグループの重み。令和 3 年度道路交通センサスの区間交通量で，出口の前（70,260 台/日）と後（68,188 台/日）の差は
# 区間の 2.9%（7〜18 時台は 3.2〜3.7%）。0.08 にすると，出口の割合は f · 0.16 / 2.16（f 0.2 / 0.4 / 0.6 で 1.5 / 3.0 / 4.4%）
_KH_W_EXIT = 0.08
KOSUGE = Environment(
    name="kosuge",
    sumocfg="../config/v2/kosuge/kosuge.sumocfg",
    mainlane_edge="KH_Zone",
    mainlane_length=_KH_LENGTH,
    zone_edges=(ZoneEdge(edge="KH_ZoneA1"), ZoneEdge(edge="KH_ZoneA2"), ZoneEdge(edge="KH_ZoneB")),
    through_lanes=(0, 1, 2, 3),  # 分岐の両側とも本線
    request_at_entry=True,
    constants=_JCT_CONSTANTS,
    groups=(
        Group(name="rt6_to_c2", route="KH_Rt6_to_C2", weight=1.0, depart_edge="KH_Rt6In"),
        Group(name="c2_to_rt6", route="KH_C2_to_Rt6", weight=1.0, depart_edge="KH_C2In"),
        # 6号 → 6号三郷線（lane0・1 → lane2 へ 1〜2 回）、C2 → C2（lane2・3 → lane1 へ 1〜2 回）
        Group(
            name="rt6_to_rt6",
            route="KH_Rt6_to_Rt6",
            weight=1.0,
            target_lane=2,
            deadline_pos=_KH_LENGTH,
            depart_edge="KH_Rt6In",
        ),
        Group(
            name="c2_to_c2",
            route="KH_C2_to_C2",
            weight=1.0,
            target_lane=1,
            deadline_pos=_KH_LENGTH,
            depart_edge="KH_C2In",
        ),
        # 小菅出口（減速車線 lane4 へ。6号からは 3〜4 回、C2 からは 1〜2 回）
        Group(
            name="rt6_to_exit",
            route="KH_Rt6_to_Exit",
            weight=_KH_W_EXIT,
            target_lane=4,
            deadline_pos=_KH_EXIT,
            depart_edge="KH_Rt6In",
        ),
        Group(
            name="c2_to_exit",
            route="KH_C2_to_Exit",
            weight=_KH_W_EXIT,
            target_lane=4,
            deadline_pos=_KH_EXIT,
            depart_edge="KH_C2In",
        ),
    ),
)

# --- 検査用（評価には使わない）: weave2 の WeaveZone を 300 m の位置で WeaveZoneA・WeaveZoneB の 2 本に切った道路網
# （tests/zone/weave2_split）。区間の連なり（v2/zone.py）で edge をまたぐ処理が、weave2 とほぼ同じ結果になることを確かめる。
# 区間の長さと締切は、つなぎ目の内部レーン（0.1 m）の分だけ weave2 より長い ---
_WEAVE2_SPLIT_LENGTH = 610.1
WEAVE2_SPLIT = WEAVE2.model_copy(
    update={
        "name": "weave2_split",
        "sumocfg": "../tests/zone/weave2_split/weave2_split.sumocfg",
        "zone_edges": (ZoneEdge(edge="WeaveZoneA"), ZoneEdge(edge="WeaveZoneB")),
        "mainlane_length": _WEAVE2_SPLIT_LENGTH,
        "groups": tuple(
            g.model_copy(update={"deadline_pos": _WEAVE2_SPLIT_LENGTH}) if g.deadline_pos is not None else g
            for g in WEAVE2.groups
        ),
    }
)

ENVIRONMENTS: dict[str, Environment] = {
    e.name: e for e in (DIVERGE, MERGE, STRAIGHT, WEAVE2, WEAVE, HAKOZAKI, ITABASHI, KOSUGE, WEAVE2_SPLIT)
}
