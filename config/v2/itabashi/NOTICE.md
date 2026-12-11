# NOTICE — Itabashi JCT - Kumanocho JCT (Shuto Expressway C2 Central Circular Route inner loop / Route 5 Ikebukuro Line, inbound)

このフォルダの道路網は OpenStreetMap のデータから作った（板橋 JCT〜熊野町 JCT（首都高 C2 内回り・5号池袋線 上り））。地図データの利用条件は下のとおり。

## Map data (OpenStreetMap)

The road network in this folder (`itabashi.nod.xml`, `itabashi.edg.xml`, `itabashi.con.xml`, `itabashi.net.xml`) was made from OpenStreetMap data.

- Map data © OpenStreetMap contributors. Available under the Open Database License (ODbL) 1.0: https://opendatacommons.org/licenses/odbl/1-0/ (see also https://www.openstreetmap.org/copyright).
- Retrieved on 2026-12-03 (JST) from the Overpass API (https://overpass-api.de/api/interpreter) with a bounding-box query for ways tagged `highway=motorway` or `highway=motorway_link` in the box (35.728, 139.693)-(35.762, 139.722) and their nodes. Database state: `osm_base=2026-12-02T18:56:39Z`.
- The geometry (coordinates and lengths) comes from OSM. The edges were re-cut by hand, and the lane counts, lane-to-lane connections and destinations were checked and corrected with reference to aerial photographs of the Geospatial Information Authority of Japan (GSI Tiles, "年度別空中写真（2019年度）") and public information from Metropolitan Expressway Company Limited (Shuto Expressway). The geometry near merge and diverge points was changed: OSM draws all branches from a single node, so the branches were laid side by side (each lane continuing a lane of the main section) until their OSM centre lines are far enough apart, and were made tangent to the main section so that the junctions do not force an unrealistically low speed. The lane width (3.5 m) is an assumption, not a measured value.
- This road network is a derived database of OSM and is offered under the ODbL 1.0. The license of this repository's code does not apply to these files.
