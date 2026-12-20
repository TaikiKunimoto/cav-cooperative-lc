#!/usr/bin/env bash
# 5G-LENA NR V2X v1.1（CTTC の ns-3-dev-v2x-v1.1 + nr v2x-1.1）に v2 との閉ループ連携を組み込む。
#   1. VaN3Twin の traci モジュール（traci-client.patch を当てたもの）を contrib/traci に写す。VaN3Twin にしかない
#      ヘッダ（地図表示・StationType・Sionna）は traci/ の代わりのヘッダで満たす（traci-client は変えない）
#   2. 改修パッチを当てる（当て済みなら何もしない）
#      lte-rlc-um.patch     サイドリンクの RLC の受信が，しばらく何も受け取らなかった送り手に同期し直す（使い回すノード用）
#      nr-net-device.patch  IP として読めない受信を，止めずに捨てて数える
#      lte-rrc-sap.patch    予約周期 250 ms の列挙値を数値に直す分岐が無いのを足す（予約周期の一覧に 250 ms を入れるため）
#      nr-sl-ue-mac-scheduler-fixed-mcs.patch  予約した送信の TB の余りまで，送るときのバッファで埋められるようにする
#                           （属性 AllocateWholeTb。既定は false＝5G-LENA のまま。v2-cosim.cc が true にする）。
#                           あわせて，自分の予約との重なりの照らし合わせで slot を numerology 2 決め打ち（rri × 4）で数えるのを直す
#   3. v2-cosim.cc を scratch に写す
# 使い方: bash cosim/ns3-v2x/setup.sh <CTTC の ns-3-dev> <VaN3Twin の ns-3-dev>
# そのあと: cd <CTTC の ns-3-dev> && ./ns3 configure --build-profile=optimized --enable-examples --disable-tests \
#   --disable-werror && ./ns3 build scratch/v2-cosim
set -euo pipefail

NS3_DIR=${1:?"usage: setup.sh <CTTC ns-3-dev (v2x-v1.1)> <VaN3Twin ns-3-dev>"}
VAN3TWIN_DIR=${2:?"usage: setup.sh <CTTC ns-3-dev (v2x-v1.1)> <VaN3Twin ns-3-dev>"}
HERE=$(cd "$(dirname "$0")" && pwd)

if [ ! -f "$NS3_DIR/contrib/nr/model/nr-sl-ue-mac-scheduler-fixed-mcs.cc" ]; then
  echo "error: $NS3_DIR/contrib/nr に nr v2x-1.1 がありません" >&2
  exit 1
fi
SRC="$VAN3TWIN_DIR/src/traci/model"
if ! grep -q "SumoLaunch" "$SRC/traci-client.cc"; then
  echo "error: $SRC/traci-client.cc に SumoLaunch がありません（先に cosim/ns3/setup.sh で traci-client.patch を当てる）" >&2
  exit 1
fi

DST="$NS3_DIR/contrib/traci"
mkdir -p "$DST/model"
cp "$SRC"/sumo-*.h "$SRC"/sumo-*.cc "$SRC"/traci-client.h "$SRC"/traci-client.cc "$DST/model/"
cp "$HERE"/traci/vehicle-visualizer.h "$HERE"/traci/StationType.h "$HERE"/traci/sionna-connection-handler.h "$DST/model/"
cp "$HERE/traci/CMakeLists.txt" "$DST/CMakeLists.txt"
echo "contrib/traci: $SRC から写した"

for name in lte-rlc-um nr-net-device lte-rrc-sap nr-sl-ue-mac-scheduler-fixed-mcs; do
  PATCH="$HERE/$name.patch"
  if patch --dry-run --reverse --force -p1 -d "$NS3_DIR" < "$PATCH" > /dev/null 2>&1; then
    echo "$name.patch: 当て済み"
  else
    patch -p1 -d "$NS3_DIR" < "$PATCH"
    echo "$name.patch: 当てた"
  fi
done

cp "$HERE/v2-cosim.cc" "$NS3_DIR/scratch/v2-cosim.cc"
echo "scratch/v2-cosim.cc <- $HERE/v2-cosim.cc"
