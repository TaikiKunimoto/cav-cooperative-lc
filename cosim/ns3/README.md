# ns-3（VaN3Twin）との閉ループ連携

v2 の通信（上り・下り・車車間）を，統計モデルの遅延とロスの代わりに ns-3 の NR-V2X（Mode 2 サイドリンク）で送受信する。
v2 側は `TraCI/v2/cosim.py`（接続）と `TraCI/v2/comm.py` の `CommLayer.external`（受信の扱い），実行は
`scripts/cosim/run_cosim.py`。仕様は `docs/spec/08_通信層.md`。

## しくみ

- SUMO は v2 が `--num-clients 2` で起動する。ns-3（このフォルダの `v2-cosim.cc`）は 2 番目の TraCI クライアントとして
  同じ SUMO に繋ぐ（命令の順番は v2 が 1，ns-3 が 2）。
- v2 と ns-3 は別の TCP 接続で，毎 step「v2 が送ったメッセージ（送り手・種類・大きさ）」と「ns-3 で受け取れた相手と遅延」を
  やり取りする（手順と，待ち合わない順番は `TraCI/v2/cosim.py` の docstring）。
- 車の ns-3 ノードは前もって作った台数（`--poolSize`）から割り当てて使い回す。路側機は固定のノード 1 つ。
  空いているノードは道路から遠く離して止める（何も受信しない）。止めている間も他の局は送り続けて RLC UM の順序番号
  （10 bit，受信の窓 512）が進むので，前の車のときの受信の状態のままだと，新しい PDU を「受信済み」とみなして捨て続ける
  ことがある（路側機からの下りを走っている間ずっと受け取れない車が出た）。そこで，サイドリンクの RLC の受信は，
  `--slRxResyncGapMs`（既定 1000）より長く何も受け取らなかった送り手の次の PDU を最初の PDU として扱い，同期し直す
  （`lte-rlc-um.patch`。0 で無効＝元の動き）。
- どのメッセージもサイドリンクのグループ宛て（225.0.0.0）の放送。上りは路側機での受信だけ，下りと車車間は車での受信だけを返す。
- 受信はその次の step から使える（最小の遅延 1 step）。

## 準備（lab-desktop での手順）

1. VaN3Twin を取得して ns-3-dev を作る（VaN3Twin の README）:

   ```bash
   cd ~/sim && git clone https://github.com/DriveX-devs/VaN3Twin.git && cd VaN3Twin
   echo | bash ./sandbox_builder.sh          # ns-3-dev（CTTC の v2x 版）と nr モジュールを取得
   ```

2. 依存（Ubuntu 22.04）。apt で入るもの:

   ```bash
   sudo apt-get install -y cmake ninja-build ccache pkg-config python3-dev sqlite3 libsqlite3-dev \
     libxml2-dev libgsl-dev libboost-all-dev libeigen3-dev libssl-dev libopencv-dev libssh-dev
   ```

   carla モジュールは libssh の見出しを読むだけ（関数は使わない）。sudo が使えないときは，`apt-get download libssh-dev` の
   deb から `usr/include/libssh` を取り出して `~/sim/deps/include` に置いてもよい（lab-desktop ではこうした）。

   VaN3Twin の carla モジュールは gRPC と protobuf（CMake の設定ファイル付き，protobuf 4.25）を要る。apt 版では足りないので，
   gRPC v1.60.0 をソースから `~/sim/deps` に入れる（sudo 不要）: `bash ~/sim/scripts/build_grpc.sh`
   （システムの OpenSSL と zlib を使う設定。BoringSSL を同梱すると OpenSSL と記号がぶつかる）。

3. このリポジトリの改修を組み込む（パッチ 3 つと，scratch へのリンク）:

   ```bash
   bash cosim/ns3/setup.sh ~/sim/VaN3Twin/ns-3-dev
   ```

   - `traci-client.patch`: TraciClient に `SumoLaunch`（false で SUMO を起動せず既にある SUMO に繋ぐ）と `SumoOrder`
     （接続直後に setOrder を送る）を足す。
   - `nr-net-device.patch`: IPv4 にも IPv6 にも読めない受信を，止めずに捨てて数える（終了時に標準エラーへ件数を出す）。
     背景の負荷を載せた run で，サイドリンクの分割（RLC）の組み直しがまれに壊れたデータを渡し，元のコードはそこで
     シミュレーション全体を止めていた（4 万件余りの受信のうち 1 件）。
   - `lte-rlc-um.patch`: サイドリンクの RLC UM の受信に属性 `NrSlRxResyncGap` を足す。その時間より長く何も受け取らなかった
     送り手から PDU が来たら，受信の状態を捨てて最初の PDU として同期し直す（終了時に標準エラーへ回数を出す）。
     使い回すノードが前の車の受信の窓を持ち越さないようにするため（上の「しくみ」）。既定 0 で元の動き。

4. 組み立てる（Ubuntu 22.04 では `--disable-werror` が要る）。automotive モジュールは carla の見出し経由で protobuf を
   読むので，`~/sim/deps/include` を全体の検索パスに足す（VaN3Twin の手順は /usr/local に入れる前提で，これが要らない）:

   ```bash
   cd ~/sim/VaN3Twin/ns-3-dev
   CMAKE_PREFIX_PATH=$HOME/sim/deps ./ns3 configure --build-profile=optimized --disable-werror \
     --enable-examples --enable-modules=automotive -- -DCMAKE_CXX_FLAGS="-isystem $HOME/sim/deps/include"
   ./ns3 build v2-cosim
   ```

## 実行

```bash
uv run python scripts/cosim/run_cosim.py --env weave --seed 1 --inflow 3000 --mlc 0.4 --out DIR
uv run python scripts/cosim/run_cosim.py ... --ns3-arg txPower=10 --ns3-arg camHz=10   # ns-3 の条件
uv run python scripts/cosim/run_cosim.py ... --fake    # ns-3 なしで v2 側だけ確かめる
```

`--fake` は全送信を 1 step 後に届ける偽の相手（`scripts/cosim/fake_ns3.py`）。統計モデルの遅延 0.1 s・ロス 0 と同じ結果になる。

ns-3 の主な条件（`--ns3-arg NAME=VALUE`）: `txPower`（dBm），`mcs`，`bandwidthBandSl`（100 kHz 単位），`numerologyBwpSl`，
`enableSensing`，`camHz`・`camSize`（各車の背景の送信），`poolSize`，`slRxResyncGapMs`，`maxLatencyMs`（`COSIM_MAX_DELAY` と揃える），
`enableChannelRandomness`・`channelUpdatePeriod`（シャドウイングとチャネルの更新。既定はどちらもなし＝例題の既定）。
