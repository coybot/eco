"""Pre-loaded obstacle maps for avoidance: buildings (GeoJSON footprints with a
height, as OpenStreetMap exports carry) and point obstacles (CSV of towers, masts,
cranes, e.g. a national obstacle file reduced to lat, lon, height).

Output is the same for every source: columns (N, 3) = (east, north, top) in local
metres from an origin, on a grid of `cell_m`. avoid.AvoidNav takes them as
known_obstacles: each column is an obstacle from the ground up to `top`.

A map only knows what it shows. New buildings, cranes, trees and wires are not on
it, so a map is a second source next to the sensors, not a replacement for them.
"""
from __future__ import annotations

import csv
import json
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

M_PER_DEG_LAT = 111320.0
LEVEL_M = 3.2              # one storey, for footprints that give levels, not height
DEFAULT_HEIGHT_M = 10.0    # a footprint with neither


def to_local(lat, lon, origin_lat, origin_lon):
    """(east, north) metres from the origin (flat-earth, fine over a few km)."""
    lat = np.asarray(lat, float)
    lon = np.asarray(lon, float)
    north = (lat - origin_lat) * M_PER_DEG_LAT
    east = (lon - origin_lon) * M_PER_DEG_LAT * math.cos(math.radians(origin_lat))
    return east, north


def _height(props: dict) -> Tuple[float, bool]:
    """(height m, known?) from OSM-style tags."""
    for key in ("height", "render_height", "building:height"):
        v = props.get(key)
        if v is not None:
            try:
                return float(str(v).replace("m", "").strip()), True
            except ValueError:
                pass
    for key in ("building:levels", "levels"):
        v = props.get(key)
        if v is not None:
            try:
                return float(v) * LEVEL_M, True
            except ValueError:
                pass
    return DEFAULT_HEIGHT_M, False


def _rings(geom: dict) -> List[List[Sequence[float]]]:
    """Outer rings (lon, lat) of a Polygon / MultiPolygon."""
    t = geom.get("type")
    if t == "Polygon":
        return [geom["coordinates"][0]]
    if t == "MultiPolygon":
        return [p[0] for p in geom["coordinates"]]
    return []


def _fill(xy: np.ndarray, cell: float) -> np.ndarray:
    """Cell centres (M, 2) inside the polygon xy (K, 2), even-odd rule; a polygon
    smaller than a cell still gives the cell it sits in."""
    lo = np.floor(xy.min(axis=0) / cell) * cell
    hi = np.ceil(xy.max(axis=0) / cell) * cell
    gx = np.arange(lo[0] + cell / 2, hi[0], cell)
    gy = np.arange(lo[1] + cell / 2, hi[1], cell)
    if len(gx) == 0 or len(gy) == 0:
        return (np.floor(xy.mean(axis=0) / cell) * cell + cell / 2)[None, :]
    X, Y = np.meshgrid(gx, gy, indexing="ij")
    px, py = X.ravel(), Y.ravel()
    inside = np.zeros(px.shape, bool)
    x0, y0 = xy[:, 0], xy[:, 1]
    x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
    for a, b, c, d in zip(x0, y0, x1, y1):
        cross = (b > py) != (d > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = a + (py - b) * (c - a) / (d - b)
        inside ^= cross & (px < xint)
    pts = np.stack([px[inside], py[inside]], axis=1)
    if len(pts) == 0:
        pts = (np.floor(xy.mean(axis=0) / cell) * cell + cell / 2)[None, :]
    return pts


def load_buildings_geojson(path: str, origin_lat: float, origin_lon: float, cell_m: float = 5.0,
                           radius_m: Optional[float] = None) -> Tuple[np.ndarray, dict]:
    """Columns (N, 3) from building footprints; info counts what was read."""
    with open(path) as f:
        doc = json.load(f)
    feats = doc.get("features", []) if doc.get("type") == "FeatureCollection" else [doc]
    cols = []
    info = dict(buildings=0, guessed_height=0, skipped=0)
    for ft in feats:
        h, known = _height(ft.get("properties") or {})
        rings = _rings(ft.get("geometry") or {})
        if not rings:
            info["skipped"] += 1
            continue
        info["buildings"] += 1
        info["guessed_height"] += 0 if known else 1
        for ring in rings:
            ll = np.asarray(ring, float)
            e, n = to_local(ll[:, 1], ll[:, 0], origin_lat, origin_lon)
            xy = np.stack([e, n], axis=1)
            if radius_m is not None and np.hypot(xy[:, 0], xy[:, 1]).min() > radius_m:
                continue
            c = _fill(xy, cell_m)
            cols.append(np.column_stack([c, np.full(len(c), h)]))
    return _merge(cols, cell_m), info


def load_obstacles_csv(path: str, origin_lat: float, origin_lon: float, cell_m: float = 5.0,
                       radius_m: Optional[float] = None) -> Tuple[np.ndarray, dict]:
    """Columns from a CSV with lat, lon and height_m (or height_ft) per obstacle."""
    cols, n = [], 0
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            k = {key.lower().strip(): v for key, v in row.items()}
            try:
                lat, lon = float(k["lat"]), float(k["lon"])
                h = float(k["height_m"]) if k.get("height_m") else float(k["height_ft"]) * 0.3048
            except (KeyError, TypeError, ValueError):
                continue
            e, nn = to_local(lat, lon, origin_lat, origin_lon)
            if radius_m is not None and math.hypot(float(e), float(nn)) > radius_m:
                continue
            c = np.floor(np.array([[float(e), float(nn)]]) / cell_m) * cell_m + cell_m / 2
            cols.append(np.column_stack([c, [h]]))
            n += 1
    return _merge(cols, cell_m), dict(obstacles=n)


def _merge(cols: Iterable[np.ndarray], cell_m: float) -> np.ndarray:
    """One column per cell, the tallest."""
    cols = [c for c in cols if len(c)]
    if not cols:
        return np.zeros((0, 3))
    a = np.concatenate(cols)
    key = np.floor(a[:, :2] / cell_m).astype(np.int64)
    order = np.lexsort((-a[:, 2], key[:, 1], key[:, 0]))
    a, key = a[order], key[order]
    first = np.ones(len(a), bool)
    first[1:] = np.any(key[1:] != key[:-1], axis=1)
    return a[first]


def load_maps(maps, origin_lat: float, origin_lon: float, cell_m: float = 5.0,
              radius_m: Optional[float] = 5000.0, log=print) -> np.ndarray:
    """Every obstacle map of a HostProfile (its .maps) as one column set."""
    out = []
    for m in maps:
        try:
            if m.kind == "buildings" and m.path.lower().endswith((".geojson", ".json")):
                c, info = load_buildings_geojson(m.path, origin_lat, origin_lon, cell_m, radius_m)
            elif m.kind == "obstacles" and m.path.lower().endswith(".csv"):
                c, info = load_obstacles_csv(m.path, origin_lat, origin_lon, cell_m, radius_m)
            else:
                continue
        except Exception as e:                      # a bad map must not stop the flight
            log(f"map {m.path}: not loaded ({e})")
            continue
        log(f"map {m.path}: {info}, {len(c)} cells")
        out.append(c)
    return _merge(out, cell_m)
