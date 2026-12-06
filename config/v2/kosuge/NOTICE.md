# NOTICE — Horikiri JCT - Kosuge JCT (Shuto Expressway C2 Central Circular Route inner loop, with the Kosuge exit)

このフォルダの道路網は OpenStreetMap のデータから作った（堀切 JCT〜小菅 JCT（首都高 C2 内回り，小菅出口を含む））。地図データの利用条件は下のとおり。

## Map data (OpenStreetMap)

The road network in this folder (`kosuge.nod.xml`, `kosuge.edg.xml`, `kosuge.con.xml`, `kosuge.net.xml`) was made from OpenStreetMap data.

- Map data © OpenStreetMap contributors. Available under the Open Database License (ODbL) 1.0: https://opendatacommons.org/licenses/odbl/1-0/ (see also https://www.openstreetmap.org/copyright).
- Retrieved on 2026-12-03 (JST) from the Overpass API (https://overpass-api.de/api/interpreter) with a bounding-box query for ways tagged `highway=motorway` or `highway=motorway_link` in the box (35.733, 139.805)-(35.762, 139.832) and their nodes. Database state: `osm_base=2026-12-02T18:54:38Z`.
- The geometry (coordinates and lengths) comes from OSM. The edges were re-cut by hand, and the lane counts, lane-to-lane connections and destinations were checked and corrected with reference to aerial photographs of the Geospatial Information Authority of Japan (GSI Tiles, "年度別空中写真（2019年度）") and public information from Metropolitan Expressway Company Limited (Shuto Expressway). The geometry near merge and diverge points was changed: OSM draws all branches from a single node, so the branches were laid side by side (each lane continuing a lane of the main section) until their OSM centre lines are far enough apart, and were made tangent to the main section so that the junctions do not force an unrealistically low speed.
- The Kosuge exit is modelled as a parallel-type deceleration lane, which OSM does not contain. The main line (OSM way 44130134) was cut at two points that are not OSM nodes, 140 m and 250 m along the way from the merge node (OSM node 3817924842): a fifth lane (the deceleration lane) was added between them, and the exit edge starts at the 250 m point and then follows the OSM exit ways. These positions were estimated with reference to public information from Shuto Expressway on the improvement work at this exit (2015-2017), GSI aerial photographs ("全国最新写真") and street-level photographs on KartaView (CC BY-SA 4.0; used only as a reference, and no imagery is included here). They are estimates (about ±20-30 m), not surveyed values. The lane width (3.5 m) is an assumption, not a measured value.
- This road network is a derived database of OSM and is offered under the ODbL 1.0. The license of this repository's code does not apply to these files.
