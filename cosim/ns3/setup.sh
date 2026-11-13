#!/usr/bin/env bash
# VaN3Twin（ns-3）に v2 との閉ループ連携を組み込む。
#   1. 改修パッチを当てる（当て済みなら何もしない）
#      traci-client.patch   TraciClient に SumoLaunch・SumoOrder を足す（v2 が起動した SUMO に 2 番目のクライアントで繋ぐ）
#      nr-net-device.patch  IP として読めない受信を，止めずに捨てて数える（負荷が高いとサイドリンクでまれに起きる）
#      lte-rlc-um.patch     サイドリンクの RLC の受信が，しばらく何も受け取らなかった送り手に同期し直す（使い回すノード用）
#   2. v2-cosim.cc を ns-3 の scratch にリンクする
# 使い方: bash cosim/ns3/setup.sh <VaN3Twin の ns-3-dev>
set -euo pipefail

NS3_DIR=${1:?"usage: setup.sh <path to VaN3Twin's ns-3-dev>"}
HERE=$(cd "$(dirname "$0")" && pwd)

if [ ! -f "$NS3_DIR/src/traci/model/traci-client.cc" ]; then
  echo "error: $NS3_DIR に src/traci/model/traci-client.cc がありません（VaN3Twin の ns-3-dev を指定する）" >&2
  exit 1
fi

for name in traci-client nr-net-device lte-rlc-um; do
  PATCH="$HERE/$name.patch"
  if patch --dry-run --reverse --force -p1 -d "$NS3_DIR" < "$PATCH" > /dev/null 2>&1; then
    echo "$name.patch: 当て済み"
  else
    patch -p1 -d "$NS3_DIR" < "$PATCH"
    echo "$name.patch: 当てた"
  fi
done

ln -sf "$HERE/v2-cosim.cc" "$NS3_DIR/scratch/v2-cosim.cc"
echo "scratch/v2-cosim.cc -> $HERE/v2-cosim.cc"
