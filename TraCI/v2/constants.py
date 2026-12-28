"""v2（EDF統一調停）の定数。

v2 は完全自己完結とし、ベースライン（v1/cav）に依存しない。物理定数（v1 と同値）もここで直接定義する。
シナリオ固有の値（本線 edge・長さ・目標レーン・route）は環境ごとに異なるため ``environment.py`` が持つ。
機構依存の評価パラメータ（R, Tc, δ, 活性化マージン）は評価で確定する暫定値（`docs/実装計画_EDF統一調停.md` §7）。
"""

# --- 物理定数（提案/ベースラインで統一。vType(accel/decel/minGap/length) と同値にする）---
# 最高速度は定数に置かず、道路の制限速度から決める（区間と手前の本線の車線の最大。Zone.max_speed → Safety.max_speed）
# 最大加速度。提案は traci 制御（speedMode 0）で vType の accel が直接指令に効かないため、本値が実効上限になる
# （_safe_accel_duration → slowDown の継続時間で accel=MAX_ACCEL にクリップ）。2.6 は SUMO passenger 既定／
# IDM 現実レンジ（Treiber&Kesting 0.8–2.5）に基づく文献値（旧 10.0 は物理限界超の非現実値）。評価で 2.0/2.6/3.0 を感度分析。
MAX_ACCEL: float = 2.0  # [m/s^2] 最大加速度（vType accel と統一。ISO 15622 の ACC の自動加速の上限）
MAX_DECEL: float = -4.5  # [m/s^2] 最大減速度（SUMO の既定値。vType decel=4.5 と統一）
# 緊急制動の上限減速度。最大減速 |MAX_DECEL| では前車速度へ揃える前にバンパー間が minGap を割るときだけ、
# ここまでの減速を許す（SUMO vType の emergencyDecel 既定値と同じ）。発動回数は結果に出力する。
EMERGENCY_DECEL: float = 9.0  # [m/s^2]
# 突発障害物になる車の減速度。指定時刻以降、この減速度で止まれば指定位置で止まれる地点に来た車を障害物にし、
# 減速させて指定位置で停車させる（1 step で止めると直後 40 m 以内の後続は物理的に止まれない）。
# 前が詰まっていれば追従の安全側（|MAX_DECEL| まで）が優先される。
OBSTACLE_DECEL: float = 2.5  # [m/s^2]
MIN_GAP: float = 2.5  # [m] 最小車間距離（SUMO の既定値。vType minGap と統一。提案は model_post_init で setMinGap）
VEH_LENGTH: float = 5.0  # [m] 車長（vType length と統一）
# 車線変更の現実性の検査（観測のみ）: 車線を移ってからこの時間以内に元の車線へ戻った回数を数える。SUMO の車線変更は
# 1 step で終わるが、現実の車は横へ移るのに数秒かかるので、この時間以内に戻るのは 1 回目が終わる前に戻ることになる
LC_REVERSAL_WINDOW: float = 3.0  # [s]
# SUMO の laneChangeMode 既定値（strategic/cooperative/speedGain/keepRight 有効・traci と衝突時は安全側）。
# off-late が活性化窓進入で車線変更を解禁するときに戻す値（TraCI ドキュメントの default 0b011001010101）
SUMO_DEFAULT_LC_MODE: int = 0b011001010101  # = 1621
FRICTION_COEFFICIENT: float = 0.7  # 摩擦係数（制動距離計算用）
TIME_STEP: float = 0.1  # [s] シミュレーション時間ステップ

# --- 機構依存パラメータ（評価で確定・暫定値）---
R: float = 50.0  # [m] 1回のLCに残す余地（多段LCの実効距離 dist=(D−pos)−(k−1)·R）
TC: float = TIME_STEP  # [s] 調停周期（Tc=シミュレーション刻みで開始、後でstepから分離可能）
DELAY: float = 0.0  # [s] 通信遅延 δ（理想0・段階4で増加。G_req の空走項 v×δ に使う）
ACTIVATION_MARGIN: float = 500.0  # [m] 早め固定活性化: 締切Dの何m手前から要求を活性化するか（分流・封鎖）
# 路側機の範囲と、要求を出せる範囲に、区間の手前の本線（MainApproach。``Environment.approach``）を含めるか。
# 0 = 区間だけ（前の版）、1 = 区間 ＋ その手前の本線（既定）。1 のとき、区間の手前でも、区間の中と同じように協調車両の割当・挿入判定・
# 速度の規則・通信・締切達成の計測が働く。突発障害物の回避の要求は、障害物の指定位置の ACTIVATION_MARGIN 手前から出す
# （区間の手前でもよい。0 のときは区間の始まりより手前にならないよう 0 に丸める）。手前の本線を持たない環境（実在の JCT）では
# 1 にしても区間だけ。
APPROACH_RANGE: float = 1.0
# 締切前の保持（Layer2._hold_before_deadline）: 挿入できていない要求車は、保持の位置までの距離が Safety.hold_region()
# （最高速度の車が止まった前の車で速度を変え始める距離）以下になったら、保持の位置を止まった前の車とみなして近づく。
# 保持の位置を、締切（2 回以上移る車は次の 1 段の締切）のこの距離だけ手前にする。締切は車線のつながりの端と重なるので、
# 端ちょうどに止めると最後の 1 step は SUMO が止める（端の停止）。端の手前で、v2 の速度の上限だけで止める。
# 距離は MIN_GAP にする: 車線の端を止まった前の車と同じに扱い、止まってから移る車の前に、渋滞で止まった車と同じ
# 車間を残す。
HOLD_END_MARGIN: float = MIN_GAP  # [m]
# 2 回以上移る要求車の保持の位置（既定 1。0 で締切 D に戻す＝比較用）。1 のとき、次の 1 段の締切（中間の締切
# D − (k − 1)·R）で止まれる速度を上限にする（EDF の鍵の実効距離と同じ前倒し）。1 回目の車線変更を締切の近くまで
# 延ばすと、止まった逆向きの要求車の真横へ入って 2 台とも動けなくなるため。
STAGE_HOLD: float = 1.0
# 封鎖の手前で車線を移らない範囲（既定 2）: 2 = 最後の 1 回（入ったら目標の車線になる）だけ止める。途中の車線へは入って
# よく、入ったあとは回避の操作（目的地の側へ、締切は封鎖の位置）で封鎖の手前で抜ける。1 = 途中の車線でも、締切の手前で
# 封鎖に途切れていれば封鎖を越えるまで移らない（比較用）。
OBSTACLE_BLOCK: float = 2.0
# 合流の速度: 合流ランプから続く車線（加速車線・補助車線）から本線へ移る要求車は、加速車線の設計到達速度まで加速してから
# 移る（本線の設計速度 100 km/h のとき 65 km/h。加速車線長は、ランプの設計速度からこの速度まで加速できる長さとして
# 計算されている。道路構造令の解説と運用（日本道路協会, 2004）表 5-14・表 5-15）。目標車線の先行車がこれより遅いときは、
# その速度まで加速すれば足りる。
# 加速しきると保持の位置の手前で止まれない（保持と同じ距離 Safety.hold_distance）位置からは、今の速度のまま移る
# （LCRequest.accelerating_to_merge）
MERGE_SPEED: float = 65.0 / 3.6  # [m/s]
# [m/s] 要求の個票の stopped_time（活性化から完了までに止まっていた時間）で、これ未満を止まっているとみなす速度
# （記録だけ。挙動には使わない）
YIELD_MIN_SPEED: float = 1.0
# 提供車の協調減速（Layer1 の提供車割当 → Layer2 の _follow_requester）を使うか。0 で Phase B の割当を行わず、
# 要求車は自力挿入・スロット整列・締切前保持だけで車線変更する（要素の除去による比較用。既定 1）。
COOP_YIELD: float = 1.0
# Layer2 で要求を処理する順を、優先度（EDF の鍵）でなく縦位置で決めるか（既定 0。1 で縦位置の前から、同じ位置なら
# 車両 ID の小さい方から）。効くのは、同じ step に同じ車線へ入る車のどちらを先に確定するか。COOP_YIELD=0 と合わせると、
# 優先度を使わない比較用の手法になる。
POSITION_ORDER: float = 0.0
# --- 任意の車線変更（速度利得）。提供車を付けず（協調しない）、必須の車線変更の邪魔をしない範囲で、速く流れている
# 隣の車線へ移る（Discretionary）。L・D・T と判定のしきい値は、調整できるパラメータとして残す ---
DISCRETIONARY_LC: float = 0.0  # 使うか（既定 0＝使わない。1 で使う）
DLC_LOOKAHEAD: float = 100.0  # [m] L: 車線ごとの速さ（前方の車の平均速度。いなければ制限速度）を測る範囲
# 速度利得の判定は SUMO の LC2013（1.27.0 の MSLCM_LC2013.cpp）と同じ形: 左右の車線ごとに、差の割合
# g = (v_隣 − v_自車線) / max(v_隣, DLC_GAIN_MIN_SPEED) を毎 step 積み上げ（自車線の方が速ければ 0.5^Δt、
# 同じなら 0.8^Δt を掛けて減らす）、積み上げが DLC_GAIN_THRESHOLD を超えて g > 0 ならその車線へ移りたい
DLC_GAIN_THRESHOLD: float = 0.2  # LC2013 の 0.2 / lcSpeedGain（lcSpeedGain の既定値 1）
DLC_GAIN_MIN_SPEED: float = 10.0  # [m/s] LC2013 の RELGAIN_NORMALIZATION_MIN_SPEED
DLC_REQUESTER_CLEARANCE: float = 50.0  # [m] D: 移る先の車線を次の目標にしている要求車の前後この距離には入らない
DLC_COOLDOWN: float = 5.0  # [s] T: 任意の車線変更のあと、次の任意の車線変更をしない時間
# 流入終了後のドレーン（掃き出し）上限時間。必須LC の締切達成率を「投入した需要」で正しく測るため、
# 流入は simulation_time で締め切り、ネット上に残る必須LC車が完了/退出するまで最大 DRAIN_MAX 秒だけ
# シミュレーションを継続する（シミュ終了時刻の打ち切りで走行途中の車を「失敗」計上しない）。
# 出口ランプ容量律速の行列（分流 f0.6×高Q）は流入締切後も捌き切りに数百秒かかるため、余裕を持った値に
# する（流入は締切済みなので停止・詰まりが無い限り行列は単調に減り必ず終了する。健全runは残タスク完了で
# 早期終了し、この上限に達するのは異常時のみ）。
DRAIN_MAX: float = 900.0  # [s]

# --- 1 本の安全車間距離から作る車の動き ---
# 追従・挿入判定・協調車両の減速・整列・保持・協調車両の選び方を、同じ 1 つの式から作る（v2/layer2/safety.py）。
#   安全な速度 vsafe(車間, v前, τ, d) = −dτ + √((dτ)² + v前² + 2d·車間)（車間は minGap 控除済み。Krauss と同じ形）:
#   前の車が d で止まっても、τ のあいだ進んでから d で止まれば最小車間距離を残せる最大の速度。
#   - 安全: τ = 反応の遅れ τr（= TIME_STEP + ACTUATION_DELAY）、d = |MAX_DECEL|
#   - ふだんの車間: τ = TIME_HEADWAY、d = COMFORT_DECEL（減速もここまで）
#   - 挿入判定: 後ろの車が気づく前の 1 step に加速する分（MAX_ACCEL·TIME_STEP）を後ろの車の速度に足し、τr・|MAX_DECEL| で数える
# 実車の加減速の遅れ（指令から実際に加減速するまで）[s]
ACTUATION_DELAY: float = 0.5
# ふだん前の車と空ける時間（時間車頭）[s]。反応の遅れ τr より長くする（協調車両が目指す車間が、入れる車間より広くなる）
TIME_HEADWAY: float = 1.0
# 快適な減速の上限 [m/s^2]（ISO 15622 の ACC の自動減速の上限）。ふだんの車間へ戻すときの減速はここまで
COMFORT_DECEL: float = 3.5
# 前の車が替わったあと（入られた・自分が移った）に、ふだんの車間をすぐには取り戻さず、そのときの時間車頭（τr 以上）から
# TIME_HEADWAY までこの時間をかけて直線で戻す [s]（車線変更のあとの車間の緩和。協調車線変更戦略 CLC が Daamen ら 2010 に
# 基づいて使う値）
RELAX_TIME: float = 20.0

# --- 車両の操作の式を協調車線変更戦略 CLC（Zheng ら, IEEE T-ITS 21(11), 2020）に合わせた版（v2/layer2/clc.py）---
# 1 で、追従・車線変更の判定・協調車両の減速・前方車間距離のための減速・締切の手前で止まるための減速・協調車両の選び方・
# 緩和を CLC の式（IDM・MOBIL の安全の判定・協調車両の加速度）にする。0（既定）は上の 1 本の安全車間距離から作る式。
# 調停と要求の枠組み（優先度・占有印・活性化・締切・協調車両を決め始める位置）はどちらも同じ。
CLC_MOTION: float = 0.0
CLC_TIME_HEADWAY: float = 1.1  # [s] IDM の時間車頭 T
CLC_LC_HEADWAY: float = 0.6  # [s] 車線変更の間と直後の時間車頭（車線変更の判定と協調車両が目指す車間にも使う）
CLC_ACCEL: float = 1.4  # [m/s^2] IDM の最大加速度 a_max
CLC_DECEL: float = (
    2.0  # [m/s^2] IDM の快適な減速 b（協調車両の減速の下限にも使う。Kesting ら 2010 の表 1 の乗用車の値）
)
CLC_MIN_GAP: float = 2.0  # [m] IDM の止まったときの車間 s0（CLC の版では車の minGap もこの値にする）
CLC_DELTA: float = 4.0  # IDM の加速の指数 δ
CLC_SAFE_DECEL: float = 3.5  # [m/s^2] 車線変更の安全の判定 b_safe
CLC_RELAX_TIME: float = 20.0  # [s] 車線変更のあとの時間車頭の戻り方の時定数 T_L
CLC_LOOKAHEAD: float = 300.0  # [m] 前の車を探す範囲（通信の範囲）。締切の手前で止まるための減速もこの距離から効く
CLC_LC_INTERVAL: float = 2.0  # [s] 車線変更のあと、次の車線変更をしない時間

# --- 通信（v2/comm.py）。上り＝各車→路側機の状態報告，下り＝路側機→各車の割当表，車車間＝要求車→周りの協調メッセージ ---
# 遅延は TIME_STEP の整数倍 [s]，ロス率は受信者ごとの平均のロス率 [0, 1)。TTL は生成（送信）から情報を使える時間 [s]（超えたら古い情報として
# 捨てる。理想通信では使われない）。遅延 0・ロス 0（既定）は理想通信で，通信層が無いときと同じ結果になる。
# 上の DELAY（Safety.g_req の空走項）とは別物。
# *_LOSS_BURST は続けて落ちるロス（2 状態の Gilbert モデル）: 直前の step に落ちたとき次の step も落ちる確率 P(L|L)。
# 0（既定）は独立なロス。0 以外はロス率以上 1 未満にする（ロス率と同じ値は独立なロスと同じ結果になる）。
UL_DELAY: float = 0.0  # [s] 上りの一方向遅延
UL_LOSS: float = 0.0  # 上りのロス率
UL_LOSS_BURST: float = 0.0  # 上りの P(L|L)（0 は独立）
UL_TTL: float = 1.0  # [s] 路側機が状態報告を使える時間（生成から）
DL_DELAY: float = 0.0  # [s] 下りの一方向遅延
DL_LOSS: float = 0.0  # 下りのロス率
DL_LOSS_BURST: float = 0.0  # 下りの P(L|L)（0 は独立）
DL_TTL: float = 1.0  # [s] 車が割当表を使える時間（生成から）
V2V_DELAY: float = 0.0  # [s] 車車間の一方向遅延
V2V_LOSS: float = 0.0  # 車車間のロス率
V2V_LOSS_BURST: float = 0.0  # 車車間の P(L|L)（0 は独立）
V2V_TTL: float = 0.5  # [s] 車が協調メッセージを使える時間（生成から）
# 状態報告を送る時刻。0（既定）: 全車が調停の step にそろって送る。1: 各車が自分の時計で送る（道路に入った step から
# Tc ごと）。路側機は調停のときに，各車から届いている最新の報告を使う（最大 Tc − TIME_STEP 古い）。
# Tc = TIME_STEP では，どちらも毎 step 全車が送るので同じ結果になる
REPORT_OWN_CLOCK: float = 0.0

# --- 通信シミュレータ（ns-3）との連携（v2/cosim.py，``--cosim-port`` のときだけ使う）---
# 届くかどうかと遅延は ns-3 が決め，上の *_DELAY・*_LOSS は使わない（TTL は使う）。メッセージの大きさは ns-3 に渡す
# 送信の大きさで，無線の資源の使い方（何サブチャネル要るか）に効く。
COSIM_MAX_DELAY: float = 1.0  # [s] これより遅れて届いた受信は使わない（ns-3 側の maxLatencyMs と揃える）
UL_MSG_BYTES: int = 300  # 状態報告の大きさ [byte]（CAM 相当）
DL_MSG_BYTES: int = 300  # 割当表の固定部分の大きさ [byte]（署名・証明書込み。状態報告にそろえる）
DL_ENTRY_BYTES: int = 30  # 割当表の 1 組あたりの大きさ [byte]
V2V_MSG_BYTES: int = 400  # 協調メッセージの大きさ [byte]（MCM 相当）
