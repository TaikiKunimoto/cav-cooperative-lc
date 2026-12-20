# ns-3（5G-LENA NR V2X v1.1）との閉ループ連携

`cosim/ns3/`（VaN3Twin の 5G-LENA）と同じやり取りで，v2 の通信を新しい 5G-LENA の NR-V2X Mode 2 サイドリンクで送受信する。
v2 側（`TraCI/v2/cosim.py`・`scripts/cosim/run_cosim.py`）は同じものを使う。

新しい 5G-LENA では，論理チャネル（LC）ごとに予約の仕方（SPS か，パケットごとに資源を取る dynamic か）と予約周期を決められ，
1 台が複数の LC・宛先を持てる。これに合わせて，メッセージの種類（上り・下り・車車間・背景の CAM）ごとに LC・宛先・予約の仕方・
予約周期を選べるようにした。

## 準備

1. CTTC の ns-3（タグ `ns-3-dev-v2x-v1.1`）と nr（タグ `v2x-1.1`）を取得する。

   ```bash
   git clone --depth 1 --branch ns-3-dev-v2x-v1.1 https://gitlab.com/cttc-lena/ns-3-dev.git ns-3-dev
   git clone --depth 1 --branch v2x-1.1 https://gitlab.com/cttc-lena/nr.git ns-3-dev/contrib/nr
   ```

2. VaN3Twin の traci モジュール（`cosim/ns3/setup.sh` で `traci-client.patch` を当てたもの）を写し，パッチを当て，
   `v2-cosim.cc` を scratch に置く。

   ```bash
   bash cosim/ns3-v2x/setup.sh <CTTC の ns-3-dev> <VaN3Twin の ns-3-dev>
   cd <CTTC の ns-3-dev>
   ./ns3 configure --build-profile=optimized --enable-examples --disable-tests --disable-werror
   ./ns3 build scratch/v2-cosim
   ```

   traci モジュールは VaN3Twin の `traci-client` をそのまま使う。VaN3Twin にしかないヘッダ（地図表示 `vehicle-visualizer.h`・
   `StationType.h`・Sionna）は `traci/` の代わりのヘッダで満たす（地図表示は繋がらない扱い，Sionna は呼ばれない）。

3. 実行は `run_cosim.py` に実行ファイルを渡す。

   ```bash
   uv run python scripts/cosim/run_cosim.py --env merge --seed 1 --inflow 3000 --mlc 0.4 --out <dir> \
     --ns3-bin <CTTC の ns-3-dev>/build/scratch/ns3.42-v2-cosim-optimized --ns3-arg RngRun=1
   ```

## 既定の値（評価の基準）

無線の既定の値は，評価の基準の設定にしてある（TSK-159）。VaN3Twin の例題（`v2v-emergencyVehicleAlert-nrv2x`）と違うものは次のとおり。
例題の値で回すときは，`--ns3-arg` で例題の値を渡す。

| 引数 | 既定（基準） | 例題（前の既定） |
|---|---|---|
| `centralFrequencyBandSl` | 5.915e9（5.915 GHz） | 5.89e9 |
| `bandwidthBandSl` | 200（20 MHz。100 kHz 単位） | 400 |
| `numerologyBwpSl` | 1 | 2 |
| `enableSensing` | true | false |
| `ReservationPeriod`（`reservationPeriod`） | 100 ms | 20 ms |
| `slMaxTxTransNumPssch` | 2 | 5 |
| `enableChannelRandomness` | true（シャドウイングとチャネルの更新） | false |
| `rsuAltitude` | 5 m | 車と同じ（1.5 m） |
| `bearerMode` | `perKindDest` | `shared` |
| `uplinkPhase`・`v2vPhase` | true | false |
| `allocateWholeTb` | true（TB の余りまで送るときのバッファで埋める） | 無い（5G-LENA のまま） |

`slSubchannelSize`（10），`txPower`（23 dBm），`poolSize`（200），`slRxResyncGapMs`（1000 ms）は例題・前の版と同じ。
乱数の系列は `RngRun` で変える（評価では seed と同じ値）。

## 追加した引数

| 引数 | 既定 | 意味 |
|---|---|---|
| `bearerMode` | `perKindDest` | `shared`: 全種類で 1 つの LC・宛先（VaN3Twin 版と同じ）。`perKindLc`: 宛先は 1 つ，種類ごとに LC（UDP ポート 8000 + 種類）。`perKindDest`: 種類ごとに宛先（225.0.0.k−1，L2 ID 254 + k） |
| `schedUplink`・`schedDownlink`・`schedV2v`・`schedCam` | `sps` | `sps` または `dynamic` |
| `rriUplinkMs`・`rriDownlinkMs`・`rriV2vMs`・`rriCamMs` | 0 | SPS の予約周期 [ms]。0 は `ReservationPeriod` |
| `enableBlindReTx` | true | フィードバックなしの再送（`slMaxTxTransNumPssch` 回まで） |
| `uplinkPhase`・`v2vPhase` | true | 各車が上り（車車間）のメッセージを自分の時計で送る。車ごとに φ ~ U[0, `phasePeriodMs`) を 1 つ引き，step の頭から φ 遅らせてソケットに渡す。遅延は渡した時刻から測り，次の step の境目より後に届いた受信は次の step で知らせる。路側機の下りはずらさない |
| `phasePeriodMs` | 0 | φ を引く範囲 [ms]。0 は step の長さ |
| `phaseStream` | 1000000 | φ を引く乱数の stream（NR の機器に割り当てる stream より大きくする） |
| `allocateWholeTb` | true | 予約した送信のたびに，TB の大きさまで，そのときのバッファの中身を載せられる（3GPP の MAC は送るときに TB を埋める）。false は 5G-LENA のまま: SPS の送信は資源を選んだときの LC ごとの大きさしか載せず，あとから増えた分は次の予約の回を待つ（`nr-sl-ue-mac-scheduler-fixed-mcs.patch` の属性 `AllocateWholeTb`） |

`shared` は LC が 1 つなので，全種類の予約の仕方と予約周期が同じでないと止まる。予約周期は資源プールの一覧
（0, 10, 20, 50, 100, 150, 200, 250, 300, 350, 400, 500, 550, 600, 750, 1000 ms。VaN3Twin 版の既定の一覧）にある値に限る。

## 通信品質の記録

`run_cosim.py` は `--recordsPrefix=<出力>/<名前>__ns3` を渡し，run の終わりに次の 4 つを書く（`recordsPrefix` が空なら書かない）。

| ファイル | 中身 |
|---|---|
| `<名前>__ns3_prr.csv` | 種類（uplink・downlink・v2v）と距離 50 m ごとに，送り手と受け手の組の数（`sent`）と，そのうち `maxLatencyMs` 以内に受け取って v2 に知らせた数（`received`）。距離はメッセージをソケットに渡したときの送り手と受け手の水平距離。受け手は，上りは路側機，下りは道路にいる全車，車車間は送り手を除く全車。2000 m 以上は最後の 1 行にまとめる |
| `<名前>__ns3_latency.csv` | 種類と距離ごとの，その受信の遅延の度数（1 ms 刻み。0 の行は書かない） |
| `<名前>__ns3_occupancy.csv` | 100 ms ごと（1000 slot / 2^μ の frame）に，送信が使った資源（slot × サブチャネル）の数（`used`），重なりを数えた使用の数（`uses`），全資源の数（`resources`）。PSCCH の記録（`SlPscchScheduling`）から数えるので，SCI 1-A を載せた送信だけが入る。SCI 1-A を載せない送信（初送の SCI が予告する盲目の再送など）は入らない。全部の送信は `_kinds.csv` の `pssch_used`・`pssch_uses` |
| `<名前>__ns3_kinds.csv` | 100 ms ごと・種類（uplink・downlink・v2v・cam。どの種類の宛先でもないものは unknown）ごとに，下の列 |

`_kinds.csv` の列（`<種類>_` を前に付ける。`vehicles`・`pssch_used`・`pssch_uses`・`rsu_used`・`pscch_decode_fail` は種類を分けない）:

| 列 | 中身 |
|---|---|
| `app_msgs`・`app_bytes` | アプリがソケットに渡したパケットの数と大きさの合計 |
| `tx_ndi1`・`tx_ndi0` | PSSCH の送信（`SlPsschScheduling`。全ノードの全送信）のうち NDI が 1（初送）・0（再送）の数 |
| `uses`・`used` | その送信が使った資源の数（重なりを数える）と，この種類の送信が使った資源の数（重なりを数えない） |
| `rsu_used` | 路側機で使われた資源の数（重なりを数えない）。路側機が送った PSSCH と，路側機の物理層に渡った受信（PSCCH を読めたもの。壊れていたものも）。路側機の位置で感じる使用率の下限（5G-LENA に CBR は無い）: 読めなかった PSCCH に加え，すでに読めた TB の盲目の再送も 5G-LENA は物理層に渡さないので入らない（読めた送信はほぼ初送の分だけになる）。路側機が受け手でない宛先（車車間・CAM）の受信も記録に出ないので入らない。種類を分けない `rsu_used` も同じ |
| `shared_uses` | 同じ slot で別の送信（種類を問わない）も使った資源での使用の数 |
| `sci_rsv`・`rsv_unused` | 予約周期が 0 より大きい SCI 1-A（SPS の予約）の数と，そのうち予約した時刻（1 周期後）に同じ先頭のサブチャネルで送らなかった数 |
| `sci_rsv_res`・`rsv_unused_res` | その予約が押さえた資源の数（サブチャネルの数 ×（1 ＋ SCI が予告した再送の数））。窓は予約した時刻ではなく SCI を送った時刻（`rsv_unused_res` は予約した時刻） |
| `rx_ndi1`・`rx_ndi0`（`_corrupt`）・`rx_sci2_corrupt` | 受け手のノードが PSCCH を読めた PSSCH（`NrSpectrumPhy` の `RxPsschTraceUe`）の数，そのうち壊れていた数，SCI 2 を読めなかった数 |
| `vehicles` | その 100 ms に道路にいた車両（ノードを割り当てた車）の数の最大 |
| `pssch_used`・`pssch_uses` | 全種類の送信が使った資源の数（重なりを数えない・数える） |
| `pscch_decode_fail` | 全ノードの PSCCH の読み損ないの数 |

受け取る前に受け手か送り手が道路を出た組は数えない。`__ns3.txt` の要約には，種類ごとの遅延の 50・90・99 % 点（全距離）と，資源の使用率の平均と最大を足す。`_kinds.csv` を足したとき（TSK-197）に，PSSCH から数えた使用率の平均と最大（`pssch_occupancy_mean`・`pssch_occupancy_max`），PSCCH と PSSCH から数えた使用の数（`pscch_uses`・`pssch_uses`），run の終わりより後の予約の数（`reservations_after_end`），窓を閉じたあとに来た路側機の資源の数（`rsu_late`。0 のはず）を要約の後ろに足した（前からある値と並びは変えていない）。

## VaN3Twin 版からの対応

| VaN3Twin 版 | この版 |
|---|---|
| MAC `NrUeMac` | `NrSlUeMac`（`SetUeMacTypeId`） |
| MAC `ReservationPeriod` | LC ごとの `SidelinkInfo::m_rri`（`rri*Ms`，既定は `ReservationPeriod`） |
| MAC `EnableBlindReTx` | LC ごとの `SidelinkInfo::m_harqEnabled` と PSFCH 周期 0（フィードバックなしの再送） |
| MAC `NumSidelinkProcess`（4） | 属性が無い（MAC の定数: 複数 PDU の HARQ プロセス 4，全体 16） |
| スケジューラ `NrSlUeMacSchedulerSimple`（`FixNrSlMcs`・`InitialNrSlMcs`） | `NrSlUeMacSchedulerFixedMcs`（`Mcs`）。`PriorityToSps`（true）・`AllowMultipleDestinationsPerSlot`（false）は既定のまま |
| `NrSlCommPreconfigResourcePoolFactory` | `NrSlCommResourcePoolFactory`。予約周期の一覧の既定が {0} になったので，VaN3Twin 版の既定の一覧を明示する |
| `LteSlTft(向き, GroupCast, 宛先 IP, L2 ID)` | `LteSlTft(向き, 宛先 IP[, ポート], SidelinkInfo)`（Groupcast，優先度 1，PDB 0 = 選択窓は `T2`） |

`EnableSensing`・`T1`・`T2`・`SlThresPsschRsrp`・`Tproc0`・`ResourcePercentage`，資源プール・帯域・伝搬（`V2V_Highway`）の設定は同じ。

## パッチ

- `lte-rlc-um.patch`: サイドリンクの RLC の受信が，しばらく何も受け取らなかった送り手に同期し直す（`cosim/ns3/` と同じ内容）
- `nr-net-device.patch`: IP として読めない受信を，止めずに捨てて数える（同上）
- `lte-rrc-sap.patch`: 予約周期 250 ms の列挙値を数値に直す分岐が無く，一覧に 250 ms を入れると止まるのを直す
- `nr-sl-ue-mac-scheduler-fixed-mcs.patch`: スケジューラ `NrSlUeMacSchedulerFixedMcs` に属性 `AllocateWholeTb`（既定 false）を足す。
  true のとき，資源を選んだときの TB の大きさのうちバッファで埋まらなかった分（SCI-2A の 5 B を除く）を，最初に割り当てた LC に足す。
  5G-LENA の SPS は，選んだときの LC ごとの大きさを予約のあいだずっと使うので，バッファが増えても余った TB に載らず，次の回（予約周期のあと）を待つ
  あわせて，新しい予約の候補を自分の既存の予約と照らし合わせるところ（`FilterTxOpportunities`）で，予約周期の繰り返しを slot に直す
  `rri × 4`（numerology 2 のときだけ正しい）を `rri × 2^numerology` に直す（TSK-197）。numerology 1 では繰り返しの半分しか照らし合わせず，
  予約周期の違う予約（例: 上り 500 ms と車車間 100 ms）が 1 台にあると自分の送信が重なって `Cannot TX while already TX.` で止まる。
  予約周期がすべて同じなら最初の 1 回で照らし合わせが済むので，結果は変わらない（全部 100 ms の run で出力が同じことを確かめた）
