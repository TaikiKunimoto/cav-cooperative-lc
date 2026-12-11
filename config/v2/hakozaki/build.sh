#!/usr/bin/env bash
# hakozaki.net.xml を plain XML（nod/edg/con。OSM から作ったもの，NOTICE.md）から作り直す。
# x/y は経度・緯度で，--proj.utm で UTM（54N）へ投影する。--lefthand: 左側通行（lane 0 = 左端）。
# Map data © OpenStreetMap contributors, ODbL 1.0（NOTICE.md）。
set -euo pipefail
cd "$(dirname "$0")"
netconvert --node-files hakozaki.nod.xml --edge-files hakozaki.edg.xml --connection-files hakozaki.con.xml \
  --lefthand true --proj.utm true --no-turnarounds true --junctions.corner-detail 5 \
  --output.street-names true --output-file hakozaki.net.xml
