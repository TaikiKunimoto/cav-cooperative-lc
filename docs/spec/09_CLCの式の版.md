# 09 車の動きの式を CLC に合わせた版（`CLC_MOTION = 1`）

`--set CLC_MOTION=1` を付けると，車の追従・車線変更の判定・協調車両の減速の式を，CLC（Y. Zheng, B. Ran, X. Qu, J. Zhang, Y. Lin, "Cooperative Lane Changing Strategies to Improve Traffic Operation and Safety Nearby Freeway Off-Ramps in a Connected and Automated Vehicles Environment," IEEE T-ITS 21(11), 2020）の IDM・MOBIL・協調車両の加速度の式に替える。既定（`CLC_MOTION = 0`）では何も変わらない（golden の `check --suite v2` が差分ゼロ）。

式は `TraCI/v2/layer2/clc.py` の `Clc` にまとめ，呼び出し側で `Clc.enabled()` によって分ける。上位層の調停（EDF の鍵・占有印・譲歩の伝播），要求の作り方，協調車両を決め始める距離（`Safety.coop_start_distance`），物理の上限（`MAX_DECEL`・`EMERGENCY_DECEL`・`MAX_ACCEL`）と緊急制動の規則，計測は既定と同じ。

## 定数（`constants.py`）

| 名前 | 値 | 意味 |
|---|---|---|
| `CLC_MOTION` | 0.0 | 1 で CLC の式。0 か 1 のほかは起動時に `ValueError` |
| `CLC_TIME_HEADWAY` | 1.1 s | IDM のふだんの時間車頭 T |
| `CLC_LC_HEADWAY` | 0.6 s | 車線変更の間の時間車頭 T_m（MOBIL の判定・協調車両の目標・目標車線の前の車への追従） |
| `CLC_ACCEL` | 1.4 m/s² | IDM の最大加速度 a |
| `CLC_DECEL` | 2.0 m/s² | IDM の快適な減速 b（協調車両の減速の下限にも使う） |
| `CLC_MIN_GAP` | 2.0 m | IDM の s0。CLC の版では SUMO の minGap もこの値にする（`Clc.sumo_min_gap`） |
| `CLC_DELTA` | 4.0 | IDM の δ |
| `CLC_SAFE_DECEL` | 3.5 m/s² | MOBIL の安全の判定 b_safe |
| `CLC_RELAX_TIME` | 20.0 s | 時間車頭を T_m から T へ戻す時定数 T_L |
| `CLC_LOOKAHEAD` | 300.0 m | 前の車を探す距離（通信の範囲） |
| `CLC_LC_INTERVAL` | 2.0 s | 車線変更を終えてから次の車線変更までの間隔 |

## 式（`Clc`）

- `desired_gap(v, Δv, T)` ＝ s0 ＋ max(0, v·T ＋ v·Δv / (2√(a·b)))（Δv は自車 − 前の車）
- `idm_accel(v, v_ref, s, v_front, T)` ＝ a·[1 − (v/v_ref)^δ − (s*/s)²]。前の車がいなければ第 3 項なし。s ≦ 0 なら −∞
- `next_speed(v, accel)` ＝ max(0, v ＋ accel·Δt)（候補の目標速度）
- `headway(since, now)`: 車線変更した（入られた）step の次の step を T_m とし，step ごとに T_m ← T_m ＋ (T − T_m)·Δt/T_L で戻す（1 次遅れ）。`since` が無ければ T
- `safe_after_change(s, v_back, a_back, v_front, a_front, v_ref)`: 2 台を今の加速度で 1 step 進めた車間と速度で，後ろの車の IDM の加速度（T_m）が −b_safe 以上か。進めた車間が 0 以下なら False
- `coop_accel(x_A, v_A, x_D, v_D, a_D)`: x_D(t＋Δt) ＝ x_D ＋ v_D·Δt ＋ a_D·Δt²/2 として，a_c ＝ (x_D(t＋Δt) − L − s0 − x_A − v_A·Δt − v_A·T_m) / (Δt²/2 ＋ T_m·Δt)。返すのは min(max(a_c, −b), a)
- `can_change_again(last, now)`: 前の車線変更の次の step から `CLC_LC_INTERVAL` が過ぎたか
- `stop_distance(v)` ＝ `desired_gap(v, v, T)`

## 呼び出し側で替わるところ

| 場所 | 既定 | `CLC_MOTION = 1` |
|---|---|---|
| `V2CAV.model_post_init` | minGap ＝ `MIN_GAP` | minGap ＝ `CLC_MIN_GAP` |
| `V2CAV.update_self_observation` | 前の車を `Safety.leader_lookahead()` まで探す | `CLC_LOOKAHEAD` まで |
| `V2CAV.control_speed` | follow・safe の 2 候補 | `_clc_follow`: IDM の加速度（v_ref は車線の制限速度，T は `Clc.headway`）を `follow` の 1 候補にする（許す減速度 `|MAX_DECEL|`）。緊急制動の判定（`_emergency_brake`）は先に同じ式で行う |
| `Layer2.execute_pairs` の挿入判定 | `_insertion_check_live` | `_insertion_check_clc`: 目標車線の後ろの車（`getNeighbors`）と前の車（`_front_neighbors`）のそれぞれについて `safe_after_change`。距離には minGap を足してバンパーの間にする。さらに `can_change_again` を満たすときだけ移る。移ったら自分と新しい後ろの車の `clc_relax_since` を今にする |
| `Layer2._slot_free` | 既定の車間 | 同じ step に同じ車線へ確定した車とのあいだも `safe_after_change`（v_ref は最高速度） |
| `Layer2._follow_requester`（協調車両） | `make_room_speed` | `coop_accel` の加速度（協調メッセージの `accel` に車線変更車両の直近の加速度を入れる）。許す減速度は `CLC_DECEL` |
| `Layer2._requester_align_to_slot` | 前が足りないときだけ下がる | 入れないあいだはいつも，目標車線の前の車に IDM（T_m）で付く。加速度は −`CLC_DECEL` で下を切る |
| `Layer2._hold_before_deadline` | 保持の位置を止まった前の車とみなす（2 候補） | `end_pos` に止まった仮の前の車を置いた IDM。`end_pos` を越えたら 0 を `|MAX_DECEL|` で |
| `Layer2._hold_region` | `Safety.hold_region()` | `CLC_LOOKAHEAD` |
| `Layer2._leaders_beyond_edge` | `net_required(v, 0) ＋ MIN_GAP` より遠い車は見ない | `desired_gap(v, v, T_m)` より遠い車は見ない。minGap は `Clc.sumo_min_gap()` |
| `RSU._find_provider` | 保持の位置の後ろで止まれるすぐ後ろの車 | `_behind_predicted`: 1 step 先の位置（今の速度 × Δt だけ進めた位置）で車線変更車両のすぐ後ろになる車。ただし b で減速しても車線変更車両の後ろ s0 に付けない車（車線変更車両が今の速度のまま進むとして，車間 − s0 ＜ max(協調車両の速度 − 車線変更車両の速度, 0)² ÷ 2b の車）は数えない（その車は横を通り過ぎる。止まった車は後ろへ下がれないので，止まった車線変更車両の横に並んで止まった車も外れて前へ進む）。その車が選べない（障害物・占有・鍵が上位）なら協調車両なし |
| `LCRequest.accelerating_to_merge` | `MAX_ACCEL` と `hold_distance` | `CLC_ACCEL` と `Clc.stop_distance` |
| `MinGapViolations` の表示 | `MIN_GAP` | `Clc.sumo_min_gap()` |

## 方式名（評価）

`scripts/eval/tsk181_jobs.py` のスイート `env5-clc`・`realjct-clc` が，`v2-clc`（`--set CLC_MOTION=1`）と `v2-clc-noyield-pos`（`--set CLC_MOTION=1,COOP_YIELD=0,POSITION_ORDER=1`）の 2 方式を回す。リストは `ideal_env5-clc.txt`・`ideal_realjct-clc.txt`（`ideal_all.txt` には入らない）。
