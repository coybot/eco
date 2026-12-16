"""obstacle_maps: GeoJSON footprints and obstacle CSVs to local columns."""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import host_profile as hp  # noqa: E402
import obstacle_maps as om  # noqa: E402

LAT, LON = 40.0, -74.0
DLON = 1.0 / (om.M_PER_DEG_LAT * math.cos(math.radians(LAT)))   # degrees per metre east
DLAT = 1.0 / om.M_PER_DEG_LAT


def square(e0, n0, size):
    pts = [(e0, n0), (e0 + size, n0), (e0 + size, n0 + size), (e0, n0 + size), (e0, n0)]
    return [[LON + e * DLON, LAT + n * DLAT] for e, n in pts]


def test_footprints_become_columns_with_their_heights(tmp_path):
    doc = {"type": "FeatureCollection", "features": [
        {"type": "Feature", "properties": {"height": "42 m"},
         "geometry": {"type": "Polygon", "coordinates": [square(100, 0, 20)]}},
        {"type": "Feature", "properties": {"building:levels": 10},
         "geometry": {"type": "MultiPolygon", "coordinates": [[square(-50, 50, 10)]]}},
        {"type": "Feature", "properties": {},
         "geometry": {"type": "Polygon", "coordinates": [square(0, -80, 3)]}},
        {"type": "Feature", "properties": {}, "geometry": {"type": "Point", "coordinates": [LON, LAT]}},
    ]}
    p = tmp_path / "osm_buildings.geojson"
    p.write_text(json.dumps(doc))
    cols, info = om.load_buildings_geojson(str(p), LAT, LON, cell_m=5.0)
    assert info == dict(buildings=3, guessed_height=1, skipped=1)
    a = cols[(cols[:, 0] > 95) & (cols[:, 0] < 125)]
    assert len(a) == 16 and np.allclose(a[:, 2], 42.0)            # 20 x 20 m at 5 m cells
    assert a[:, 0].min() > 100 and a[:, 0].max() < 120
    b = cols[cols[:, 0] < -40]
    assert len(b) == 4 and np.allclose(b[:, 2], 10 * om.LEVEL_M)
    c = cols[cols[:, 1] < -70]
    assert len(c) == 1 and c[0, 2] == om.DEFAULT_HEIGHT_M          # smaller than a cell: one


def test_obstacle_csv_and_load_maps_take_the_tallest(tmp_path):
    csvp = tmp_path / "obstacles.csv"
    csvp.write_text("lat,lon,height_ft,type\n"
                    f"{LAT + 200 * DLAT},{LON},500,TOWER\n"
                    f"{LAT + 201 * DLAT},{LON + DLON},100,POLE\n"
                    "bad,row,,\n")
    cols, info = om.load_obstacles_csv(str(csvp), LAT, LON, cell_m=5.0)
    assert info["obstacles"] == 2
    assert len(cols) == 1 and abs(cols[0, 2] - 500 * 0.3048) < 1e-6   # same cell: the tallest
    maps = [hp.MapData("obstacles", str(csvp)), hp.MapData("buildings", str(tmp_path / "missing.geojson"))]
    said = []
    allc = om.load_maps(maps, LAT, LON, log=said.append)
    assert len(allc) == 1 and any("not loaded" in s for s in said)
