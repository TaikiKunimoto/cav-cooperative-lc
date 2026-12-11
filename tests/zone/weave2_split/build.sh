#!/usr/bin/env bash
# weave2_split.net.xml を作る（区間の連なりの検査用）。config/v2/weave2 と同じ netconvert の設定（車線幅 3.5 m）で、
# WeaveZone を 300 m の位置で WeaveZoneA（300 m）と WeaveZoneB（310 m）に切る。nod/edg/con/rou は weave2 の写しを直したもの。
set -euo pipefail
cd "$(dirname "$0")"
netconvert --node-files weave2_split.nod.xml --edge-files weave2_split.edg.xml --connection-files weave2_split.con.xml \
  --default.lanewidth 3.50 --output-file weave2_split.net.xml
