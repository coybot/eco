"""Coybot's own obstacle avoidance: one layer for every vehicle on ArduPilot and PX4.

Why it lives here and not in the flight controller: ArduCopter and ArduRover can brake
at and steer round obstacles themselves, but ArduPlane, QuadPlane and every PX4
vehicle cannot in an autonomous mode (PX4 v1.17 brakes only in Position mode with a
pilot on the sticks). So the companion does it, through the same non-blocking
position commands the SDKs already send on both autopilots.

How it works, each tick of a goto():
  1. A 360-degree range scan (any RangeSensor: the Godot sim's obstacle_scan today)
     is turned into points and added to an ObstacleMap (voxels, forgotten after
     `map_ttl_s` without a new hit).
  2. If the straight line to the target is clear at the flying height (inflated by
     the vehicle's clearance), the target is commanded directly.
  3. Otherwise, a vehicle that may climb and can clear the obstacle below its
     altitude limit climbs over it (fixed-wing prefers this: turning is costly);
     else an A* route round the obstacles at this height is planned on a 2D grid
     and a "carrot" point along it, the farthest still in clear line of sight within
     `lookahead_m`, is commanded.
  4. A vehicle that can stop (copter, rover, hovering VTOL) brakes when something is
     inside its stopping distance in the direction it is moving.

Frames: local ENU metres from the takeoff point, as the Backend seam's poses are
(east, north, up). Commands go out as (north, east, up), as Backend.goto() takes them.
Unknown space is treated as free; the route is re-planned as the scan sees more.
That is safe only at a speed that stops inside what the sensors see, and with
sensors facing the way it goes: plan_for_host() works both out from the vehicle's
HostProfile (detected flight controller, airframe, sensors, maps).
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, replace
from typing import Callable, Optional, Protocol, Sequence, Tuple

import numpy as np


# --------------------------------------------------------------------------- profiles
@dataclass(frozen=True)
class AvoidProfile:
    """How one vehicle class avoids. Distances in metres, times in seconds."""
    name: str
    res_m: float            # planning grid / map voxel size
    clearance_m: float      # keep at least this far from any obstacle
    lookahead_m: float      # farthest carrot along a route
    max_range_m: float      # sensor range asked for
    window_margin_m: float  # planning window around start and goal
    can_climb: bool         # may change height to pass over obstacles
    climb_first: bool       # prefer climbing over a detour (fixed-wing)
    climb_margin_m: float   # pass this far above the highest obstacle seen
    climb_gradient: float   # max climb per metre flown (fixed-wing); 0 = climbs in place
    can_stop: bool          # can brake to a hover / standstill
    decel_mss: float        # braking deceleration for the stopping distance
    map_ttl_s: float        # forget a voxel this long after its last hit
    period_s: float         # control tick
    detour_ratio: float     # climb instead when the detour is this much longer
    band_m: float           # obstacles within +-band of the flying height block the way
    turn_radius_m: float = 0.0  # fixed-wing: smallest turn it flies (0 = turns on the spot)
    turn_speed_mps: float = 0.0  # the speed turn_radius_m holds at (0: unknown, no scaling)
    reach_m: float = 0.0    # farthest target sent from where it is (0 = any). An ArduPlane
                            # VTOL flies a farther GUIDED point on the wing, not as a hover
    az_deg: Tuple[float, ...] = tuple(range(0, 360, 10))
    el_deg: Tuple[float, ...] = (-30.0, -10.0, 0.0, 10.0, 30.0, 60.0)


PROFILES = {
    "quadcopter": AvoidProfile("quadcopter", res_m=1.0, clearance_m=3.0, lookahead_m=16.0,
                               max_range_m=40.0, window_margin_m=40.0, can_climb=True,
                               climb_first=False, climb_margin_m=3.0, climb_gradient=0.0,
                               can_stop=True, decel_mss=2.0, map_ttl_s=120.0, period_s=0.3,
                               detour_ratio=2.0, band_m=3.0),
    "rover": AvoidProfile("rover", res_m=0.5, clearance_m=1.5, lookahead_m=5.0,
                          max_range_m=25.0, window_margin_m=30.0, can_climb=False,
                          climb_first=False, climb_margin_m=0.0, climb_gradient=0.0,
                          can_stop=True, decel_mss=0.8, map_ttl_s=120.0, period_s=0.3,
                          detour_ratio=1e9, band_m=0.0,
                          el_deg=(0.0, 10.0, 30.0)),
    "fixedwing": AvoidProfile("fixedwing", res_m=5.0, clearance_m=30.0, lookahead_m=150.0,
                              max_range_m=250.0, window_margin_m=400.0, can_climb=True,
                              climb_first=True, climb_margin_m=25.0, climb_gradient=0.10,
                              can_stop=False, decel_mss=0.0, map_ttl_s=300.0, period_s=0.5,
                              detour_ratio=1.0, band_m=25.0, turn_radius_m=60.0,
                              el_deg=(-20.0, -12.0, -8.0, -5.0, -3.0, -1.0, 0.0, 1.0, 3.0,
                                      5.0, 7.0, 10.0, 13.0, 17.0, 22.0, 30.0, 45.0)),
}
PROFILES["vtol"] = replace(PROFILES["fixedwing"], name="vtol")
PROFILES["vtol_hover"] = replace(PROFILES["quadcopter"], name="vtol_hover", max_range_m=60.0)


def profile_for(vehicle_class: str, hovering: bool = False) -> AvoidProfile:
    if vehicle_class == "vtol" and hovering:
        return PROFILES["vtol_hover"]
    return PROFILES.get(vehicle_class, PROFILES["quadcopter"])


# ------------------------------------------------------------ fitting to the vehicle
@dataclass
class AvoidPlan:
    """How avoidance fits one vehicle, worked out from its HostProfile (what it
    is, how it flies, what it can see, which maps it carries)."""
    profile: AvoidProfile
    strategy: str                       # sensors+map | sensors | map | none
    speed_cap_mps: Optional[float]      # fastest it can go and still stop in what it sees
    face_travel: bool                   # turn the sensors toward where it is going
    seen_range_m: float                 # farthest it sees ahead (0 = blind)
    covers_all_round: bool
    can_fly: bool                       # False: avoidance cannot work with this kit
    warnings: Tuple[str, ...] = ()
    view_half_deg: Optional[float] = None   # half the widest forward view (None: all round)

    def describe(self) -> str:
        p = self.profile
        out = [f"avoidance for {p.name}: {self.strategy}"]
        out.append(f"  sees {self.seen_range_m:.0f} m ahead"
                   + (", all round" if self.covers_all_round else ", ahead only"))
        if self.speed_cap_mps is not None:
            out.append(f"  speed limit {self.speed_cap_mps:.1f} m/s (so it can stop in what it sees)")
        if self.face_travel:
            out.append("  turns to face where it is going")
        if p.turn_radius_m and p.climb_gradient > 0:
            out.append(f"  plans turns of {p.turn_radius_m:.0f} m radius, climbs {p.climb_gradient * 100:.0f} m per 100 m")
        elif p.turn_radius_m:
            out.append(f"  steers like a car (turns no tighter than {p.turn_radius_m:.1f} m): "
                       "reverses for room to turn")
        out += [f"  warning: {w}" for w in self.warnings]
        if not self.can_fly:
            out.append("  NOT ENABLED: nothing to avoid with")
        return "\n".join(out)


REACTION_S = 1.0      # a control tick + the autopilot taking a new target + its own ramp
LOOMING_SPEED_MPS = 3.0   # with only a camera
FACE_GIVE_UP_S = 8.0      # asked to turn on the spot and no turn by then: it does not
REVERSE_M = 2.0           # a car-steered rover backs up at most this far for room to turn
REVERSE_SPEED_MPS = 0.6


def _covered_bins(sensors, step=10):
    """Body-frame azimuth bins (degrees, CCW from forward) any sensor looks into."""
    bins = set()
    for s in sensors:
        if s.hfov_deg >= 359:
            return set(range(0, 360, step))
        half = max(s.hfov_deg, 2.0) / 2
        for b in range(0, 360, step):
            d = (b - s.az_deg + 180) % 360 - 180
            if abs(d) <= half:
                bins.add(b)
    return bins


def stop_speed(range_m: float, clearance_m: float, decel_mss: float,
               reaction_s: float = REACTION_S) -> float:
    """Fastest speed v with v * reaction + v^2 / (2 a) <= range - clearance."""
    room = max(0.0, range_m - clearance_m)
    a = max(decel_mss, 0.1)
    return a * (-reaction_s + math.sqrt(reaction_s ** 2 + 2 * room / a))


def plan_for_host(host, vehicle_class: Optional[str] = None, hovering: bool = False) -> AvoidPlan:
    """Fit avoidance to the vehicle `host` describes (a host_profile.HostProfile).

    vehicle_class: quadcopter | rover | fixedwing | vtol; None reads it from host.
    The rules, in plain words:
      * a multicopter or rover may go only as fast as lets it stop inside what
        its sensors see, and with sensors that see only ahead it turns to face
        where it is going;
      * a plane uses its own tightest turn and best climb, and needs to see at
        least one turn plus the clearance ahead, or a map of what is there;
      * a pre-loaded map counts as seeing what is on it (but not what is not);
      * with no sensor and no map there is nothing to avoid with."""
    if vehicle_class is None:
        v = getattr(host.vehicle, "value", None)
        vehicle_class = {"copter": "quadcopter", "plane": "fixedwing"}.get(v, v or "quadcopter")
    base = profile_for(vehicle_class, hovering)
    warn = []
    sensors = [s for s in host.obstacle_sensors() if s.direction_known() or s.hfov_deg >= 359]
    for s in host.obstacle_sensors():
        if s not in sensors:
            warn.append(f"{s.name}: not used, its pointing direction is unknown (set its mount in config)")
    # Looking roughly level counts for avoiding; straight down (a height rangefinder) does not.
    level = [s for s in sensors if s.el_deg is None or abs(s.el_deg) - s.vfov_deg / 2 < 45]
    bins = _covered_bins(level)
    all_round = len(bins) >= 36
    ahead = [s for s in level if 0 in _covered_bins([s])]
    seen = max((s.max_range_m for s in ahead), default=0.0)
    seen_any = max((s.max_range_m for s in level), default=0.0)
    kinds = host.map_kinds()
    has_map = bool(kinds & {"buildings", "obstacles"})
    cams = [s for s in host.sensors if s.kind == "camera" and s.direction_known()
            and abs(s.el_deg) < 45 and abs((s.az_deg + 180) % 360 - 180) < 45]
    strategy = ("sensors+map" if level and has_map else "sensors" if level
                else "map" if has_map else "none")
    looming = not level and bool(cams)
    if looming:          # a plain forward camera: time to contact from looming
        strategy = "camera (looming)" + ("+map" if has_map else "")

    prof = base
    speed_cap = None
    face = bool(level) and not all_round
    can_fly = strategy != "none"
    half_from = [s for s in ahead] or cams
    if not can_fly:
        warn.append("no obstacle sensor and no obstacle map found")
    if base.climb_gradient > 0 and not hovering:            # wingborne
        r = host.turn_radius_m or base.turn_radius_m
        g = host.climb_gradient
        g = base.climb_gradient if g is None else min(0.25, max(0.03, 0.8 * g))
        prof = replace(prof, turn_radius_m=float(r), climb_gradient=float(g),
                       turn_speed_mps=float(host.cruise_speed_mps.value or 0.0))
        need = r + base.clearance_m
        if level:
            prof = replace(prof, max_range_m=min(base.max_range_m, seen_any),
                           lookahead_m=min(base.lookahead_m, max(seen - base.clearance_m, 2 * base.res_m)))
        if looming and not has_map:
            warn.append(f"a camera alone warns about 3 s ahead, but this plane needs {need:.0f} m "
                        "to turn away: carry a map or fly above the roofs")
        if level and seen < need and not has_map:
            warn.append(f"sees {seen:.0f} m ahead but needs {need:.0f} m to turn away "
                        f"(turn {r:.0f} m + clearance {base.clearance_m:.0f} m): carry a map "
                        "or fly above the roofs")
        face = False                                        # a plane always faces its way
    elif looming:
        # Looming warns about 3 s before contact and needs texture; keep slow.
        speed_cap = LOOMING_SPEED_MPS
        face = vehicle_class != "rover"
        prof = replace(prof, max_range_m=min(base.max_range_m, 3.0 * LOOMING_SPEED_MPS * 2),
                       lookahead_m=min(base.lookahead_m, 8.0))
        warn.append("single camera: sees only what it is closing on, needs texture, "
                    "misses wires and blank walls; speed held low")
    elif level:                                             # multicopter / rover / hover
        dec = getattr(getattr(host, "decel_mss", None), "value", None)
        if dec:                       # what the autopilot is set to brake at, with margin
            prof = replace(prof, decel_mss=min(base.decel_mss, 0.7 * float(dec)))
        speed_cap = stop_speed(seen, base.clearance_m, prof.decel_mss) if seen > 0 else 0.0
        if host.cruise_speed_mps.value:
            speed_cap = min(speed_cap, float(host.cruise_speed_mps.value))
        prof = replace(prof, max_range_m=min(base.max_range_m, seen_any),
                       lookahead_m=min(base.lookahead_m, max(seen - base.clearance_m, 2 * base.res_m)))
        if seen <= base.clearance_m:
            warn.append(f"sees only {seen:.1f} m ahead, inside its {base.clearance_m:.1f} m clearance")
            can_fly = has_map
        if base.can_climb and not any((s.el_deg or 0) + s.vfov_deg / 2 >= 30 for s in level):
            warn.append("cannot see above itself: climbs over obstacles only as far as it saw their tops")
    if vehicle_class == "rover":
        face = False                                        # it drives the way it faces
        if host.turn_radius_m:                              # car-steered: cannot turn on the spot
            prof = replace(prof, turn_radius_m=float(host.turn_radius_m))
    if strategy == "map":
        warn.append("map only: obstacles not on the map (new buildings, cranes, trees, wires) are not avoided")
    half = max((s.hfov_deg for s in half_from), default=0.0) / 2 if face else None
    return AvoidPlan(prof, strategy, speed_cap, face, float(seen), all_round, can_fly,
                     tuple(dict.fromkeys(warn)), half or None)


# --------------------------------------------------------------------------- sensing
class RangeSensor(Protocol):
    mount_up_m: float       # optional: sensor height above the pose (default 0)

    def scan(self, pose_enu: Tuple[float, float, float], az_deg: Sequence[float],
             el_deg: Sequence[float], max_range: float) -> Optional[np.ndarray]:
        """Ranges (len(el), len(az)) in metres from local ENU `pose_enu` (east,
        north, up[, compass heading in radians]). Each value: a range = a hit;
        inf (or -1) = looked that way and nothing within max_range; NaN = did not
        look that way (outside the field of view, a dropped return). az counter-
        clockwise from east, el up +. None when the sensor has nothing (it then counts as unhealthy)."""


def scan_points(pose_enu, az_deg, el_deg, ranges) -> np.ndarray:
    """Hit points (N, 3) in local ENU from a scan."""
    r = np.asarray(ranges, dtype=np.float64)
    az = np.radians(np.asarray(az_deg, dtype=np.float64))[None, :]
    el = np.radians(np.asarray(el_deg, dtype=np.float64))[:, None]
    ok = np.isfinite(r) & (r > 0)
    r = np.where(ok, r, 0.0)
    dx = np.cos(el) * np.cos(az)
    dy = np.cos(el) * np.sin(az)
    dz = np.sin(el) * np.ones_like(az)
    p = np.stack([dx * r, dy * r, dz * r], -1)[ok]
    return p + np.asarray(pose_enu[:3], dtype=np.float64)


def roof_bounds(pose_enu, az_deg, el_deg, ranges, cap_m: float = math.inf) -> np.ndarray:
    """Where a ray hits a wall and the next ray up passes over it (or hits
    something much farther), the wall may reach as high as that upper ray at the
    wall's range. One point there per such pair, so a building is not taken for
    much lower than the scan can rule out. Far away the next ray up can be 100 m
    higher, and such phantom towers left a plane no way in to its target, so the
    point is put no more than `cap_m` above the hit; the bound tightens by itself
    as the vehicle closes in."""
    r = np.asarray(ranges, dtype=np.float64)
    el = np.asarray(el_deg, dtype=np.float64)
    az = np.radians(np.asarray(az_deg, dtype=np.float64))
    o = np.asarray(pose_enu[:3], dtype=np.float64)
    out = []
    for i in range(len(el) - 1):
        lo, hi = r[i], r[i + 1]
        ok = np.isfinite(lo) & (lo > 0)
        # Ranges: a value = a hit; inf or negative = looked, nothing there;
        # NaN = not looked at (outside the sensor's view, or a dropped return).
        looked_clear = np.isinf(hi) | (hi < 0)
        over = looked_clear | (np.isfinite(hi) & (hi > lo * 1.5 + 2.0))
        unseen = np.isnan(hi)
        sel = ok & (over | unseen)
        if not sel.any():
            continue
        e0 = math.radians(el[i])
        horiz = lo[sel] * math.cos(e0)
        z_hit = o[2] + horiz * math.tan(e0)
        z = np.minimum(o[2] + horiz * math.tan(math.radians(el[i + 1])), z_hit + cap_m)
        # Nothing looked above this hit: its top is unknown, so never assume it
        # can be flown over (a radar's +15 deg edge once passed for a roof).
        z = np.where(unseen[sel], UNKNOWN_TOP_M, z)
        out.append(np.stack([o[0] + horiz * np.cos(az[sel]), o[1] + horiz * np.sin(az[sel]), z], -1))
    return np.concatenate(out) if out else np.zeros((0, 3))


UNKNOWN_TOP_M = 10_000.0     # height given to an obstacle whose top was not seen


class ObstacleMap:
    """Sparse voxels of seen obstacle points, each with the time of its last hit."""

    def __init__(self, res_m: float, ttl_s: float):
        self.res = float(res_m)
        self.ttl = float(ttl_s)
        self.vox: dict = {}
        self.cols = np.zeros((0, 3))  # pre-loaded map: (east, north, top) columns, never forgotten

    def add_columns(self, cols: np.ndarray) -> None:
        """Obstacles from the ground up to a top height, one per map cell."""
        c = np.asarray(cols, float).reshape(-1, 3)
        if len(c):
            self.cols = np.concatenate([self.cols, c])

    def add(self, points: np.ndarray, t: float) -> None:
        if len(points) == 0:
            return
        for k in map(tuple, np.floor(points / self.res).astype(np.int64)):
            self.vox[k] = t

    def prune(self, t: float) -> None:
        old = [k for k, tk in self.vox.items() if t - tk > self.ttl]
        for k in old:
            del self.vox[k]

    def points(self, zlo: float = -math.inf, zhi: float = math.inf) -> np.ndarray:
        """Voxel centres (N, 3) whose height is within [zlo, zhi]."""
        if self.vox:
            k = np.array(list(self.vox.keys()), dtype=np.float64)
            c = (k + 0.5) * self.res
            c = c[(c[:, 2] >= zlo) & (c[:, 2] <= zhi)]
        else:
            c = np.zeros((0, 3))
        if len(self.cols):
            # A column reaches into [zlo, zhi] when its top is at least zlo; its
            # highest point in there is min(top, zhi).
            m = self.cols[self.cols[:, 2] >= max(zlo, 0.0)]
            if len(m):
                m = m.copy()
                m[:, 2] = np.minimum(m[:, 2], zhi)
                c = np.concatenate([c, m])
        return c


# --------------------------------------------------------------------------- geometry
def _seg_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distance of each 2D point in p (N, 2) from the segment a-b."""
    ab = b - a
    L2 = float(ab @ ab)
    if L2 < 1e-9:
        return np.linalg.norm(p - a, axis=1)
    t = np.clip(((p - a) @ ab) / L2, 0.0, 1.0)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


def segment_clear(obs_xy: np.ndarray, a, b, clearance: float) -> bool:
    if len(obs_xy) == 0:
        return True
    return bool(_seg_dist(obs_xy, np.asarray(a[:2], float), np.asarray(b[:2], float)).min() > clearance)


def corridor_top(obs: np.ndarray, a, b, clearance: float) -> Optional[float]:
    """Highest obstacle point within `clearance` of the 2D segment a-b, or None."""
    if len(obs) == 0:
        return None
    near = _seg_dist(obs[:, :2], np.asarray(a[:2], float), np.asarray(b[:2], float)) <= clearance
    return float(obs[near, 2].max()) if near.any() else None


def first_block_dist(obs_xy: np.ndarray, a, b, clearance: float) -> Optional[float]:
    """Along-track distance from a to the first obstacle within clearance of a-b."""
    if len(obs_xy) == 0:
        return None
    a2, b2 = np.asarray(a[:2], float), np.asarray(b[:2], float)
    near = _seg_dist(obs_xy, a2, b2) <= clearance
    if not near.any():
        return None
    ab = b2 - a2
    L = float(np.linalg.norm(ab))
    if L < 1e-6:
        return 0.0
    return float(max(0.0, ((obs_xy[near] - a2) @ (ab / L)).min()))


def plan_2d(obs_xy: np.ndarray, start, goal, res: float, clearance: float,
            margin: float, max_cells: int = 400_000):
    """A* on an 8-connected grid round obstacle points inflated by `clearance`.

    Returns [(x, y), ...] from start to goal, or None. Cells near the start and the
    goal are freed so a vehicle already inside the inflation can still leave."""
    s = np.asarray(start[:2], float)
    g = np.asarray(goal[:2], float)
    lo = np.minimum(s, g) - margin
    hi = np.maximum(s, g) + margin
    shape = np.ceil((hi - lo) / res).astype(int) + 1
    if shape[0] * shape[1] > max_cells:
        res = float(math.sqrt((hi - lo).prod() / max_cells)) + 1e-6
        shape = np.ceil((hi - lo) / res).astype(int) + 1
    nx, ny = int(shape[0]), int(shape[1])
    blocked = np.zeros((nx, ny), dtype=bool)
    if len(obs_xy):
        ij = np.floor((obs_xy - lo) / res).astype(int)
        inb = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny)
        hit = np.zeros((nx, ny), dtype=bool)
        hit[ij[inb, 0], ij[inb, 1]] = True
        rc = int(math.ceil(clearance / res))
        for dx in range(-rc, rc + 1):
            for dy in range(-rc, rc + 1):
                if dx * dx + dy * dy > rc * rc:
                    continue
                src = hit[max(0, -dx):nx - max(0, dx), max(0, -dy):ny - max(0, dy)]
                blocked[max(0, dx):nx - max(0, -dx), max(0, dy):ny - max(0, -dy)] |= src
    si = tuple(np.clip(np.floor((s - lo) / res).astype(int), 0, [nx - 1, ny - 1]))
    gi = tuple(np.clip(np.floor((g - lo) / res).astype(int), 0, [nx - 1, ny - 1]))
    hitc = hit if len(obs_xy) else np.zeros((nx, ny), dtype=bool)
    for c in (si, gi):
        # Free only the inflation round the start and goal, never a seen obstacle: a
        # vehicle already too close may leave, but not route along the wall it is near.
        r = int(math.ceil(clearance / res))
        sl = (slice(max(0, c[0] - r), c[0] + r + 1), slice(max(0, c[1] - r), c[1] + r + 1))
        blocked[sl] &= hitc[sl]
        blocked[c] = False
    # Soft cost: cells within 2x clearance of an obstacle cost extra, so routes keep
    # off the inflation edge instead of hugging it.
    near = np.zeros((nx, ny), dtype=bool)
    if len(obs_xy):
        rn = int(math.ceil(2.0 * clearance / res))
        for dx in range(-rn, rn + 1):
            for dy in range(-rn, rn + 1):
                if dx * dx + dy * dy > rn * rn:
                    continue
                src = hitc[max(0, -dx):nx - max(0, dx), max(0, -dy):ny - max(0, dy)]
                near[max(0, dx):nx - max(0, -dx), max(0, dy):ny - max(0, -dy)] |= src
    SQ2 = math.sqrt(2.0)
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]

    def h(c):
        dx, dy = abs(c[0] - gi[0]), abs(c[1] - gi[1])
        return (dx + dy) + (SQ2 - 2.0) * min(dx, dy)

    gcost = {si: 0.0}
    parent = {si: None}
    openq = [(h(si), 0.0, si)]
    closed = set()
    while openq:
        _, gc, c = heapq.heappop(openq)
        if c in closed:
            continue
        if c == gi:
            path = []
            while c is not None:
                path.append((lo[0] + (c[0] + 0.5) * res, lo[1] + (c[1] + 0.5) * res))
                c = parent[c]
            path.reverse()
            path[0] = (float(s[0]), float(s[1]))
            path[-1] = (float(g[0]), float(g[1]))
            return path
        closed.add(c)
        for dx, dy, w in moves:
            n = (c[0] + dx, c[1] + dy)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny) or blocked[n] or n in closed:
                continue
            if dx and dy and (blocked[c[0] + dx, c[1]] or blocked[c[0], c[1] + dy]):
                continue        # no corner cutting
            ng = gc + w * (1.5 if near[n] else 1.0)
            if ng < gcost.get(n, math.inf):
                gcost[n] = ng
                parent[n] = c
                heapq.heappush(openq, (ng + h(n), ng, n))
    return None


def path_length(path) -> float:
    return float(sum(math.dist(path[i], path[i + 1]) for i in range(len(path) - 1)))


def carrot(path, obs_xy: np.ndarray, clearance: float, lookahead: float):
    """The farthest path point within `lookahead` (along the path) that the start
    still sees in a clear straight line. When the vehicle is already closer than
    `clearance` to something, a line is clear if it gets no closer than now."""
    if len(obs_xy):
        here = float(np.linalg.norm(obs_xy - np.asarray(path[0], float), axis=1).min())
        clearance = min(clearance, 0.95 * here)
    best = path[1] if len(path) > 1 else path[0]
    run = 0.0
    for i in range(1, len(path)):
        run += math.dist(path[i - 1], path[i])
        if run > lookahead:
            break
        if segment_clear(obs_xy, path[0], path[i], clearance):
            best = path[i]
    return best


def predict_arc(p2, heading: float, target2, radius: float, length: float,
                step: float = 5.0) -> np.ndarray:
    """The ground track (N, 2) a vehicle at p2 flying `heading` (radians, from
    east) traces while turning toward target2 no tighter than `radius`."""
    pos = np.asarray(p2[:2], dtype=np.float64).copy()
    tgt = np.asarray(target2[:2], dtype=np.float64)
    h = float(heading)
    out = [pos.copy()]
    max_turn = step / max(radius, 1e-6)
    for _ in range(int(length / step)):
        want = math.atan2(tgt[1] - pos[1], tgt[0] - pos[0])
        dh = (want - h + math.pi) % (2 * math.pi) - math.pi
        h += max(-max_turn, min(max_turn, dh))
        pos = pos + step * np.array([math.cos(h), math.sin(h)])
        out.append(pos.copy())
        if np.linalg.norm(tgt - pos) < step:
            break
    return np.array(out)


def arc_clear(obs_xy: np.ndarray, arc: np.ndarray, clearance: float) -> bool:
    if len(obs_xy) == 0 or len(arc) < 2:
        return True
    for i in range(len(arc) - 1):
        if not segment_clear(obs_xy, arc[i], arc[i + 1], clearance):
            return False
    return True


# --------------------------------------------------------------------------- navigator
@dataclass
class AvoidStats:
    ticks: int = 0
    direct: int = 0
    routed: int = 0
    climbs: int = 0
    brakes: int = 0
    no_route: int = 0
    sensor_misses: int = 0
    turns_to_look: int = 0
    backoffs: int = 0
    max_alt_m: float = 0.0
    turn_radius_m: float = 0.0      # fixed-wing: the turn it was seen to fly (0: not yet)
    reverses: int = 0


class AvoidNav:
    """Blocking, obstacle-avoiding goto for one vehicle.

    pose_fn() -> (east, north, up, yaw) local, or None
    send_fn(north, east, up) -> bool    non-blocking position target
    brake_fn() -> None                  hold position (copter / rover / hover)
    profile_fn() -> AvoidProfile        lets a VTOL switch between hover and wingborne
    """

    def __init__(self, sensor: RangeSensor, pose_fn: Callable, send_fn: Callable,
                 profile_fn: Callable[[], AvoidProfile], brake_fn: Optional[Callable] = None,
                 max_alt_m: float = 120.0, log: Callable[[str], None] = print,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable = time.sleep,
                 face_travel: bool = False, known_obstacles: Optional[np.ndarray] = None,
                 view_half_deg: Optional[float] = None, reverse_fn: Optional[Callable] = None):
        """face_travel: send a heading toward each target too (send_fn then gets
        it as a 4th argument, compass degrees), so sensors that see only ahead
        look where the vehicle goes. known_obstacles: (N, 3) local ENU points
        from a pre-loaded map, avoided like seen ones and never forgotten.
        view_half_deg: with face_travel, how far either side of its heading the
        sensors see; a vehicle that can stop then turns on the spot before it
        moves somewhere outside that (it would otherwise fly into space it has
        never looked at)."""
        self.face_travel = bool(face_travel)
        self.view_half = view_half_deg
        self._face_hdg = None
        self._speed = 0.0
        self._turn_obs: list = []      # fixed-wing: radii seen while turning hard
        self._face_since = None        # (time, yaw) when it was last asked to turn on the spot
        self.turns_on_command = True   # learnt False when asked to turn and it does not
        self._last_hdg = None          # (time, heading) of the last wingborne tick
        self.known = np.zeros((0, 3)) if known_obstacles is None else np.asarray(known_obstacles, float)
        self._pose = None
        self.sensor = sensor
        self.pose_fn = pose_fn
        self.send_fn = send_fn
        self.brake_fn = brake_fn
        # reverse_fn(speed_mps): drive straight back (a car-steered rover); None if it cannot
        self.reverse_fn = reverse_fn
        self._rev_from = None          # where the current reverse started
        self._rev_next = -math.inf     # no new reverse before this (one per 6 s)
        self._braking = None           # (time, speed) of the last brake, until it has stopped
        self.profile_fn = profile_fn
        self.max_alt = float(max_alt_m)
        self.log = log
        self.clock = clock
        self.sleep = sleep
        self.map: Optional[ObstacleMap] = None
        self.stats = AvoidStats()
        self._hist: list = []
        self._crumbs: list = []
        self._backing = False
        self._prog = None
        self._cmd = None
        self._carrot = None

    # --- one tick -----------------------------------------------------------
    def _sense(self, prof: AvoidProfile, pose) -> bool:
        if self.map is None or self.map.res != prof.res_m:
            old = self.map
            self.map = ObstacleMap(prof.res_m, prof.map_ttl_s)
            self.map.add_columns(self.known)
            if old is not None:                  # keep what was seen across a switch
                self.map.add(np.array([(k[0] + .5, k[1] + .5, k[2] + .5) for k in old.vox], float)
                             .reshape(-1, 3) * old.res, self.clock())
        # The sensor sits `mount_up_m` above the pose (a rover's, off the ground).
        org = (float(pose[0]), float(pose[1]), float(pose[2]) + float(getattr(self.sensor, "mount_up_m", 0.0)))
        # The heading rides along as a 4th value (compass radians) for sensors that
        # see only part of the circle; points are made from the first three.
        look = org + (float(pose[3]),) if len(pose) > 3 else org
        r = self.sensor.scan(look, prof.az_deg, prof.el_deg, prof.max_range_m)
        now = self.clock()
        if r is None:
            self.stats.sensor_misses += 1
            return False
        self.map.add(scan_points(org, prof.az_deg, prof.el_deg, r), now)
        if prof.climb_gradient > 0:          # fixed-wing decides heights from these
            self.map.add(roof_bounds(org, prof.az_deg, prof.el_deg, r, prof.climb_margin_m), now)
        self.map.prune(now)
        return True

    def _stuck(self, p, window_s: float = 4.0, moved_m: float = 1.0) -> bool:
        now = self.clock()
        if self._prog is None or np.linalg.norm(p[:2] - self._prog[1][:2]) >= moved_m:
            self._prog = (now, np.asarray(p, float).copy())
            return False
        if now - self._prog[0] > window_s:
            self._prog = (now, np.asarray(p, float).copy())
            return True
        return False

    def _crumb(self, p) -> None:
        """Remember a place it was clear of everything (1 m apart, the last 60)."""
        if not self._crumbs or np.linalg.norm(self._crumbs[-1][:2] - p[:2]) >= 1.0:
            self._crumbs.append(np.asarray(p, float).copy())
            del self._crumbs[:-60]

    def _velocity(self, pose, window_s: float = 1.0):
        """Velocity over about the last second of poses. Two poses a tick apart
        gave 7 m/s for a copter flying 4 (positions arrive in bursts), and
        braking on that slowed every leg."""
        now = self.clock()
        self._hist.append((now, np.asarray(pose[:3], float)))
        while len(self._hist) > 2 and now - self._hist[1][0] >= window_s:
            self._hist.pop(0)
        t0, p0 = self._hist[0]
        if now - t0 < 0.2:
            return None
        return (self._hist[-1][1] - p0) / (now - t0)

    def _send(self, n, e, u, why, prof: Optional[AvoidProfile] = None):
        """Send a target only when it has really moved (or what we are doing
        changed): PX4 starts a fresh speed profile on every new target, and a
        new one every tick held a copter to a third of its speed."""
        u = min(float(u), self.max_alt)
        if prof is not None and prof.reach_m > 0 and self._pose is not None:
            de, dn = float(e) - float(self._pose[0]), float(n) - float(self._pose[1])
            d = math.hypot(de, dn)
            if d > prof.reach_m:
                k = prof.reach_m / d
                e, n = float(self._pose[0]) + de * k, float(self._pose[1]) + dn * k
        cmd = (float(n), float(e), u, why)
        if self._cmd is not None and self._cmd[3] == why:
            step = 0.5 if prof is None else max(0.5, 0.15 * prof.lookahead_m)
            if self._pose is not None and self._speed < 0.3:
                # Finer for a stopped vehicle near its target: a VTOL parked on a short
                # carrot 2.3 m from the goal never got the goal (a 2.3 m change, under
                # the 2.4 m step), and sat there 13 min.
                near = math.hypot(float(e) - float(self._pose[0]), float(n) - float(self._pose[1]))
                step = min(step, max(0.5, 0.5 * near))
            if math.dist(cmd[:3], self._cmd[:3]) < step:
                return
        if self.face_travel and self._pose is not None:
            de, dn = float(e) - float(self._pose[0]), float(n) - float(self._pose[1])
            hdg = math.degrees(math.atan2(de, dn)) % 360.0 if math.hypot(de, dn) > 1.0 else None
            if (hdg is not None and self.view_half is not None and why not in ("face", "back_off")
                    and (prof is None or prof.can_stop) and len(self._pose) > 3
                    and self.turns_on_command):
                yaw = math.degrees(float(self._pose[3]))          # compass, as poses carry it
                err = (hdg - yaw + 180.0) % 360.0 - 180.0
                moving = self._speed > 1.0
                if (abs(err) > max(10.0, self.view_half) and prof is not None and moving
                        and abs(err) < self.view_half + 60.0):
                    # Already moving and a modest turn: keep moving inside what it can
                    # see, along the edge of its view toward the new way, while it
                    # turns; a sudden stop overshot. From a standstill, or for a big
                    # turn, it turns on the spot first.
                    edge = math.radians(yaw + math.copysign(max(0.0, self.view_half - 5.0), err))
                    reach = min(math.hypot(de, dn), prof.lookahead_m)
                    q = (float(self._pose[0]) + reach * math.sin(edge), float(self._pose[1]) + reach * math.cos(edge))
                    obs = self.map.points(float(self._pose[2]) - prof.band_m, float(self._pose[2]) + prof.band_m)
                    if reach > 1.0 and segment_clear(obs[:, :2], self._pose, q, prof.clearance_m):
                        self.send_fn(q[1], q[0], u, hdg)
                        self._cmd = (q[1], q[0], u, why)
                        self.log(f"AVOID {why} (turning, inside the view): N={q[1]:.1f} E={q[0]:.1f}")
                        return
                if abs(err) > max(10.0, self.view_half):
                    # Look before moving: turn on the spot toward where it is going.
                    here = (float(self._pose[1]), float(self._pose[0]), float(self._pose[2]))
                    if (self._cmd is not None and self._cmd[3] == "face"
                            and math.dist(here, self._cmd[:3]) < 0.5 and self._face_hdg is not None
                            and abs((hdg - self._face_hdg + 180.0) % 360.0 - 180.0) < 5.0):
                        t0, yaw0 = self._face_since
                        turned = abs((yaw - yaw0 + 180.0) % 360.0 - 180.0)
                        if self.clock() - t0 < FACE_GIVE_UP_S or turned >= 10.0:
                            return
                        # Asked to turn and it did not (an ArduPilot VTOL hovering in
                        # GUIDED ignores the heading): stop asking, and move on at the
                        # speed its sensors allow. Waiting held it still for 42 min.
                        self.turns_on_command = False
                        self.log(f"AVOID: the vehicle did not turn on command in {FACE_GIVE_UP_S:.0f} s; "
                                 "moving without turning to look first")
                        self.send_fn(n, e, u, hdg)
                        self._cmd = cmd
                        return
                    self._face_hdg = hdg
                    self._face_since = (self.clock(), yaw)
                    self.stats.turns_to_look += 1
                    self.log(f"AVOID face: turning to {hdg:.0f} deg before moving")
                    self.send_fn(float(self._pose[1]), float(self._pose[0]), float(self._pose[2]), hdg)
                    self._cmd = (float(self._pose[1]), float(self._pose[0]), float(self._pose[2]), "face")
                    return
            self.send_fn(n, e, u, hdg)
        else:
            self.send_fn(n, e, u)
        self._cmd = cmd
        self.log(f"AVOID {why}: N={n:.1f} E={e:.1f} up={u:.1f}")

    def step(self, target_enu, prof: AvoidProfile) -> Optional[str]:
        """One control tick toward target (east, north, up). Returns what it did."""
        pose = self.pose_fn()
        if pose is None:
            return None
        self._pose = pose
        self.stats.ticks += 1
        self.stats.max_alt_m = max(self.stats.max_alt_m, float(pose[2]))
        v = self._velocity(pose)
        self._speed = 0.0 if v is None else float(np.hypot(v[0], v[1]))
        if not self._sense(prof, pose):
            if prof.can_stop and self.brake_fn is not None:
                self.brake_fn()
                return "brake_no_sensor"
        p = np.asarray(pose[:3], float)
        tgt = np.asarray(target_enu, float)
        if prof.climb_gradient > 0:
            return self._step_wing(p, tgt, prof, v)
        cur_alt = float(p[2])
        want_alt = float(tgt[2])
        fly_alt = max(cur_alt, want_alt) if prof.can_climb else want_alt
        band_lo = min(cur_alt, want_alt) - prof.band_m
        band_hi = max(cur_alt, want_alt) + prof.band_m
        if not prof.can_climb:                      # ground vehicle: its own height
            band_lo, band_hi = cur_alt + 0.15, cur_alt + 2.5
        obs = self.map.points(band_lo, band_hi)
        obs_xy = obs[:, :2]

        # 0a. a car-steered rover with a wall close ahead: it must roll forward to
        # turn, so a detour to the side drove it into the wall a little more each
        # time it braked and set off again. Reverse straight back for room first.
        r = self._reverse(p, pose, obs_xy, prof)
        if r is not None:
            return r

        # 0. far too close: something inside 35 % of the clearance (it overshot a
        # stop, slid sideways, or the wall was out of view). Back off, and keep at
        # it until 60 % (a single threshold made it bob in and out of a tight gap).
        if prof.can_stop and len(obs_xy):
            rel = p[:2] - obs_xy
            d = np.linalg.norm(rel, axis=1)
            limit = 0.6 * prof.clearance_m
            near = d < limit
            # Stuck: no metre of progress in 4 s (a detour whose next point is
            # where it already is, pressed into a tight gap): treat it the same.
            stuck = self._stuck(p) and d.min() < prof.clearance_m
            if stuck:
                near = d < prof.clearance_m
            self._backing = bool(near.any())
            if not near.any() and (d.min() >= prof.clearance_m):
                self._crumb(p)
            if near.any():
                # Normally a short step straight away from what is near. But if a
                # wall lies between it and the last place it was clear, it has
                # overshot through that wall, and "away from the nearest wall"
                # would push it deeper in: then it goes back to that place.
                q = None
                # (voxel centres sit up to res/sqrt(2) off the wall face)
                if self._crumbs and not segment_clear(obs_xy, self._crumbs[-1], p, 0.75 * prof.res_m):
                    q = self._crumbs[-1][:2]
                if q is None:
                    w = 1.0 / np.maximum(d[near], 0.1)
                    away = (rel[near] * w[:, None]).sum(axis=0)
                    n = float(np.linalg.norm(away))
                    q = p[:2] + away / n * (prof.clearance_m - float(d[near].min()) + 0.5) if n > 1e-6 else None
                if q is not None:
                    self.stats.backoffs += 1
                    self._carrot = None
                    self._send(q[1], q[0], float(p[2]) if prof.can_climb else want_alt, "back_off", prof)
                    return "back_off"
        elif prof.can_stop:
            self._crumb(p)

        # 4. brake: something in the vehicle's path, inside its stopping distance.
        # The path is a corridor of half the clearance either side of the
        # velocity: walls beside a street are not in it.
        if self._braking is not None:
            # Stay stopped until it has: the speed estimate restarts after a brake,
            # and with none yet the next tick sent it on. An ArduPlane VTOL in
            # QLOITER still did 5.8 m/s there and ran into the building.
            t0, sp0 = self._braking
            moving = v is None or float(np.linalg.norm(v[:2])) > 0.5
            if moving and self.clock() - t0 < sp0 / max(prof.decel_mss, 0.5) + 2.0:
                return "brake"
            self._braking = None
        if prof.can_stop and v is not None and self.brake_fn is not None:
            sp = float(np.linalg.norm(v[:2]))
            if sp > 0.3 and len(obs_xy):
                stop = sp * REACTION_S + sp * sp / (2.0 * prof.decel_mss) + prof.clearance_m * 0.5
                u = v[:2] / sp
                rel = obs_xy - p[:2]
                along = rel @ u
                side = np.abs(rel @ np.array([-u[1], u[0]]))
                inway = (along > 0) & (along < stop) & (side < 0.5 * prof.clearance_m)
                if inway.any():
                    self.log(f"AVOID brake: obstacle {float(along[inway].min()):.1f} m ahead at "
                             f"{sp:.1f} m/s (stops in {stop:.1f} m); {len(obs_xy)} points in the map")
                    self.stats.brakes += 1
                    self.brake_fn()
                    self._cmd = None
                    self._hist = []          # the speed before the stop no longer applies
                    self._braking = (self.clock(), sp)
                    return "brake"

        # 2. straight line clear at this height
        if segment_clear(obs_xy, p, tgt, prof.clearance_m):
            self.stats.direct += 1
            self._carrot = None
            self._send(tgt[1], tgt[0], max(want_alt, fly_alt if cur_alt > want_alt + 1 and
                                           not self._descent_clear(p, tgt, prof) else want_alt),
                       "direct", prof)
            return "direct"

        # 3a. climb over, if it can and it is worth it
        route = None
        if prof.can_climb:
            allobs = self.map.points(-math.inf, math.inf)
            top = corridor_top(allobs, p, tgt, prof.clearance_m)
            need = None if top is None else top + prof.climb_margin_m
            if need is not None and need <= self.max_alt:
                direct_len = float(np.linalg.norm(tgt[:2] - p[:2]))
                if not prof.climb_first:
                    route = plan_2d(obs_xy, p, tgt, prof.res_m, prof.clearance_m,
                                    prof.window_margin_m)
                worth = prof.climb_first or route is None or \
                    path_length(route) > prof.detour_ratio * max(direct_len, 1.0)
                if worth:
                    feasible = True
                    if prof.climb_gradient > 0:          # wingborne: climb while flying
                        blk = first_block_dist(obs_xy, p, tgt, prof.clearance_m) or 0.0
                        feasible = (need - cur_alt) <= max(0.0, blk - prof.clearance_m) * prof.climb_gradient
                    self.stats.climbs += 1
                    if cur_alt < need - 1.0 and (prof.climb_gradient == 0 or not feasible):
                        # climb in place (copter) / circle up (fixed-wing) first
                        self._send(p[1], p[0], need, "climb")
                        return "climb"
                    self._send(tgt[1], tgt[0], need, "over", prof)
                    return "over"

        # 3b. route round at this height
        kept = self._keep_carrot(p, tgt, obs_xy, prof) if route is None else None
        if kept is not None:
            self.stats.routed += 1
            self._send(kept[1], kept[0], fly_alt if prof.can_climb else want_alt, "route", prof)
            return "route"
        if route is None:
            route = plan_2d(obs_xy, p, tgt, prof.res_m, prof.clearance_m, prof.window_margin_m)
        if route is None:
            self.stats.no_route += 1
            if prof.can_stop and self.brake_fn is not None:
                self.brake_fn()
                self._cmd = None
                return "no_route"
            self._send(p[1], p[0], min(self.max_alt, cur_alt + prof.climb_margin_m), "no_route_circle")
            return "no_route"
        self.stats.routed += 1
        c = carrot(route, obs_xy, prof.clearance_m, prof.lookahead_m)
        self._carrot = c
        self._send(c[1], c[0], fly_alt if prof.can_climb else want_alt, "route", prof)
        return "route"

    def _reverse(self, p, pose, obs_xy, prof: AvoidProfile) -> Optional[str]:
        """A car-steered rover (turn_radius_m > 0 on a ground profile) that is
        slow, with something inside its turning room ahead (2 turn radii plus the
        clearance, a car's width either side), backs straight up: up to
        REVERSE_M, while the way behind is clear. None when it need not."""
        R = prof.turn_radius_m
        if (self.reverse_fn is None or R <= 0 or prof.can_climb or prof.climb_gradient > 0
                or len(pose) < 4 or not len(obs_xy)):
            self._rev_from = None
            return None
        yaw = float(pose[3])
        fwd = np.array([math.sin(yaw), math.cos(yaw)])           # compass yaw -> east, north
        rel = obs_xy - p[:2]
        along = rel @ fwd
        side = np.abs(rel @ np.array([-fwd[1], fwd[0]]))
        room = 2.0 * R + prof.clearance_m
        width = 0.5 * prof.clearance_m + R
        ahead = (along > 0) & (along < room) & (side < width)
        behind = (along < 0) & (along > -(1.0 + 0.5 * prof.clearance_m)) & (side < 0.5 * prof.clearance_m)
        if self._rev_from is None:
            if (not ahead.any() or self._speed > 0.5 or behind.any()
                    or self.clock() < self._rev_next):
                return None
            self._rev_from = p[:2].copy()
            self.log(f"AVOID reverse: {float(along[ahead].min()):.1f} m ahead, needs {room:.1f} m "
                     "to turn; backing up")
        done = float(np.linalg.norm(p[:2] - self._rev_from)) >= REVERSE_M
        if done or behind.any() or not ahead.any():
            # Then drive on (route round) for a while before it may back up again:
            # it must not reverse down the street.
            self._rev_from = None
            self._rev_next = self.clock() + 6.0
            if self.brake_fn is not None:
                self.brake_fn()
            self._cmd = None
            self._hist = []
            return None
        if not self.reverse_fn(REVERSE_SPEED_MPS):
            # The autopilot will not back up (PX4 here): stop asking.
            self.log("AVOID: the vehicle cannot be told to reverse; turning in place of backing up")
            self.reverse_fn = None
            self._rev_from = None
            return None
        self.stats.reverses += 1
        self._carrot = None
        self._cmd = None
        return "reverse"

    def _turn_radius(self, p, prof: AvoidProfile, v) -> float:
        """The turn a fixed-wing really flies. The bank limit alone said 23 m for an
        ArduPlane that flew 22-24 m/s; its path-following controller turned about
        57 m and it flew into a tower it had seen. So: the planned radius scaled to
        the speed it is really flying, or the radius it was seen to turn at while
        turning hard, whichever is wider."""
        r = prof.turn_radius_m
        if v is None:
            return r
        sp = float(np.hypot(v[0], v[1]))
        if prof.turn_speed_mps > 0 and sp > prof.turn_speed_mps:
            r *= (sp / prof.turn_speed_mps) ** 2
        now = self.clock()
        if sp > 3.0:
            hdg = math.atan2(v[1], v[0])
            last, self._last_hdg = self._last_hdg, (now, hdg)
            if last is not None and self._cmd is not None and 0.1 < now - last[0] < 3.0:
                w = abs((hdg - last[1] + math.pi) % (2 * math.pi) - math.pi) / (now - last[0])
                want = math.atan2(self._cmd[0] - p[1], self._cmd[1] - p[0])
                err = abs((want - hdg + math.pi) % (2 * math.pi) - math.pi)
                if err > math.radians(45.0) and w > 0.02:      # it should be turning its hardest
                    self._turn_obs = (self._turn_obs + [sp / w])[-20:]
        if len(self._turn_obs) >= 5:
            seen = float(np.median(self._turn_obs))
            self.stats.turn_radius_m = round(seen, 1)
            r = max(r, seen)
        return r

    def _step_wing(self, p, tgt, prof: AvoidProfile, v) -> str:
        """A fixed-wing tick. It cannot stop or turn on the spot, so:
        cruise at a height that clears everything seen near the way to the target
        (up to the altitude limit); count as blocking only what it cannot climb
        over in the distance before it gets there (climb_gradient); fly straight
        if nothing blocks, else round what does along an A* route, climbing all
        the while; with no route, turn to the most open heading and climb."""
        r = self._turn_radius(p, prof, v)
        if r > prof.turn_radius_m:
            prof = replace(prof, turn_radius_m=r)
        cur = float(p[2])
        want = float(tgt[2])
        allobs = self.map.points()
        top = corridor_top(allobs, p, tgt, prof.clearance_m)
        cruise = want
        if top is not None:
            cruise = max(want, top + prof.climb_margin_m)
        cruise = min(cruise, self.max_alt)
        if cur > cruise + 1.0 and not self._descent_clear(p, tgt, prof):
            cruise = min(cur, self.max_alt)          # stay up until the way down is clear

        block = self._wing_blockers(allobs, p, cur, cruise, prof)
        why = "over" if cruise > want + 1.0 else "direct"
        if why == "over":
            self.stats.climbs += 1
        heading = None if v is None or np.linalg.norm(v[:2]) < 3.0 else math.atan2(v[1], v[0])

        def flyable(c2) -> bool:
            """The curve it will really fly to c2 (it cannot turn on the spot:
            a straight-line check let a plane swing wide into a tower)."""
            if heading is None or prof.turn_radius_m <= 0:
                return True
            arc = predict_arc(p, heading, c2, 1.3 * prof.turn_radius_m,
                              min(prof.lookahead_m * 1.5, np.linalg.norm(np.asarray(c2[:2]) - p[:2]) + 50.0))
            return arc_clear(block, arc, 0.8 * prof.clearance_m)

        if segment_clear(block, p, tgt, prof.clearance_m) and flyable(tgt):
            self.stats.direct += 1
            self._carrot = None
            self._send(tgt[1], tgt[0], cruise, why, prof)
            return why
        c = self._keep_carrot(p, tgt, block, prof)
        if c is None:
            route = plan_2d(block, p, tgt, prof.res_m, prof.clearance_m, prof.window_margin_m)
            if route is not None:
                c = carrot(route, block, prof.clearance_m, prof.lookahead_m)
        if c is not None and flyable(c):
            self.stats.routed += 1
            self._carrot = c
            self._send(c[1], c[0], cruise, "route", prof)
            return "route"
        if heading is not None and prof.turn_radius_m > 0:
            # The planned point needs a turn it cannot fly safely: pick, from a fan
            # of headings, the point whose real curve is clear and gets nearest the
            # target.
            best, best_d = None, math.inf
            for k in range(-9, 10):
                a = heading + k * math.pi / 12.0
                c2 = p[:2] + prof.lookahead_m * np.array([math.cos(a), math.sin(a)])
                if not segment_clear(block, p, c2, prof.clearance_m) or not flyable(c2):
                    continue
                d = float(np.linalg.norm(c2 - tgt[:2]))
                if d < best_d:
                    best, best_d = c2, d
            if best is not None:
                self.stats.routed += 1
                self._carrot = None
                self._send(best[1], best[0], cruise, "turn", prof)
                return "turn"
        # No way through at any height it can reach: head for open air, climbing.
        self.stats.no_route += 1
        up = self.max_alt
        block = self._wing_blockers(allobs, p, cur, up, prof)
        best, best_score = None, -math.inf
        for k in range(36):
            a = k * math.pi / 18.0
            end = p[:2] + 300.0 * np.array([math.cos(a), math.sin(a)])
            free = first_block_dist(block, p, end, prof.clearance_m)
            free = 300.0 if free is None else free
            turn = 0.0 if heading is None else abs((a - heading + math.pi) % (2 * math.pi) - math.pi)
            score = free - 20.0 * turn
            if score > best_score:
                best, best_score = end, score
        self._carrot = None
        self._send(best[1], best[0], up, "escape", prof)
        return "escape"

    def _wing_blockers(self, obs, p, cur, cruise, prof) -> np.ndarray:
        """2D points of obstacles a fixed-wing at `cur` climbing (or descending) at
        climb_gradient toward `cruise` would come within band_m of vertically."""
        if len(obs) == 0:
            return np.zeros((0, 2))
        d = np.linalg.norm(obs[:, :2] - p[:2], axis=1)
        reach = prof.climb_gradient * np.maximum(0.0, d - prof.clearance_m)
        alt_there = cur + np.clip(cruise - cur, -reach, reach)
        keep = (obs[:, 2] > alt_there - prof.band_m) & (obs[:, 2] < alt_there + prof.band_m + 400.0)
        return obs[keep, :2]

    def _keep_carrot(self, p, tgt, obs_xy, prof) -> Optional[tuple]:
        """The detour point already being flown to, while it is still clear from
        here, not yet reached and nearer the target than we are. Re-planning every
        tick flipped the route from one side of a tower to the other, and a
        fixed-wing that cannot follow such flips flew into the tower."""
        c = self._carrot
        if c is None:
            return None
        c2 = np.asarray(c, float)
        # A plane nearing its point starts circling it (ArduPlane at WP_LOITER_RAD,
        # about one turn radius), so it gets a fresh point well before that.
        if np.linalg.norm(c2 - p[:2]) < max(0.3 * prof.lookahead_m, 1.5 * prof.turn_radius_m):
            return None
        if np.linalg.norm(c2 - tgt[:2]) >= np.linalg.norm(p[:2] - tgt[:2]):
            return None
        if not segment_clear(obs_xy, p, c2, prof.clearance_m):
            return None
        return c

    def _descent_clear(self, p, tgt, prof) -> bool:
        """May we come down to the target's height on the way there?"""
        obs = self.map.points(float(tgt[2]) - prof.band_m, float(p[2]) + prof.band_m)
        return segment_clear(obs[:, :2], p, tgt, prof.clearance_m)

    # --- whole leg ------------------------------------------------------------
    def goto(self, north_m: float, east_m: float, up_m: float, tol_m: float = 1.5,
             timeout_s: Optional[float] = None, should_stop: Optional[Callable] = None) -> bool:
        """Fly to (north, east, up) round obstacles; True on arrival (within tol_m
        horizontally and max(tol_m, 1.5 m) vertically)."""
        prof = self.profile_fn()
        tgt = (float(east_m), float(north_m), float(up_m))
        pose = self.pose_fn()
        if pose is None:
            self.log("AVOID: no pose")
            return False
        dist = math.dist(pose[:2], tgt[:2])
        if timeout_s is None:
            timeout_s = 60.0 + 4.0 * dist
        deadline = self.clock() + timeout_s
        self._cmd = None
        self._carrot = None
        vtol = abs(tol_m)
        while self.clock() < deadline:
            if should_stop is not None and should_stop():
                return False
            prof = self.profile_fn()
            pose = self.pose_fn()
            if pose is not None and math.dist(pose[:2], tgt[:2]) <= tol_m and \
                    (not prof.can_climb or abs(pose[2] - tgt[2]) <= max(vtol, 1.5)
                     or prof.climb_gradient > 0):
                self.log(f"AVOID arrived N={north_m:.1f} E={east_m:.1f}")
                return True
            self.step(tgt, prof)
            self.sleep(prof.period_s)
        self.log(f"AVOID timed out going to N={north_m:.1f} E={east_m:.1f}")
        return False
