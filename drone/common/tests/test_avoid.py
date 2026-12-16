"""avoid.py on a box world with simple vehicle models (no autopilot, no sim).

Each vehicle model follows the last commanded target the way its SDK's position
command does: copter and rover move straight at it, the fixed-wing flies at a fixed
speed with a limited turn rate and climb gradient and circles a point it reaches.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import avoid  # noqa: E402


class Box:
    def __init__(self, x0, y0, x1, y1, top):
        self.lo = np.array([x0, y0, 0.0])
        self.hi = np.array([x1, y1, top])

    def ray(self, o, d, rmax):
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (self.lo - o) / d
            t2 = (self.hi - o) / d
        tmn = np.nanmax(np.minimum(t1, t2))
        tmx = np.nanmin(np.maximum(t1, t2))
        if tmx < max(tmn, 0.0) or tmn > rmax:
            return -1.0
        return max(tmn, 0.0)

    def inside(self, p, pad=0.0):
        return bool(np.all(p >= self.lo - pad) and np.all(p <= self.hi + pad))


class BoxSensor:
    def __init__(self, boxes):
        self.boxes = boxes

    def scan(self, pose, az_deg, el_deg, max_range):
        o = np.asarray(pose[:3], float)
        out = np.full((len(el_deg), len(az_deg)), -1.0)
        for i, e in enumerate(el_deg):
            for j, a in enumerate(az_deg):
                er, ar = math.radians(e), math.radians(a)
                d = np.array([math.cos(er) * math.cos(ar), math.cos(er) * math.sin(ar), math.sin(er)])
                best = -1.0
                for b in self.boxes:
                    t = b.ray(o, d, max_range)
                    if t >= 0 and (best < 0 or t < best):
                        best = t
                out[i, j] = best
        return out


class Sim:
    """Simulated clock + a vehicle following the commanded (north, east, up)."""

    def __init__(self, kind, start, speed, boxes):
        self.kind = kind
        self.p = np.asarray(start, float)
        self.heading = 0.0
        self.speed = speed
        self.cmd = None
        self.t = 0.0
        self.boxes = boxes
        self.hit = False
        self.track = [self.p.copy()]

    def clock(self):
        return self.t

    def pose(self):
        return (self.p[0], self.p[1], self.p[2], 0.0)

    def send(self, n, e, u):
        self.cmd = np.array([e, n, u if self.kind != "rover" else 0.0])
        return True

    def brake(self):
        self.cmd = self.p.copy()

    def sleep(self, dt):
        steps = max(1, int(dt / 0.05))
        for _ in range(steps):
            self._move(dt / steps)
        self.t += dt

    def _move(self, dt):
        if self.cmd is None:
            return
        d = self.cmd - self.p
        if self.kind in ("copter", "rover"):
            dist = float(np.linalg.norm(d))
            if dist > 1e-6:
                self.p = self.p + d / dist * min(dist, self.speed * dt)
        else:                                   # fixed-wing
            horiz = d[:2]
            want = math.atan2(horiz[1], horiz[0])
            if np.linalg.norm(horiz) < 40.0:    # circle the point
                want = math.atan2(-(self.p[0] - self.cmd[0]), self.p[1] - self.cmd[1])
            err = (want - self.heading + math.pi) % (2 * math.pi) - math.pi
            self.heading += max(-0.4 * dt, min(0.4 * dt, err))
            step = self.speed * dt
            self.p[0] += math.cos(self.heading) * step
            self.p[1] += math.sin(self.heading) * step
            self.p[2] += max(-0.1 * step, min(0.10 * step, d[2]))
        for b in self.boxes:
            if b.inside(self.p):
                self.hit = True
        self.track.append(self.p.copy())


def run(kind, vclass, start, goal_enu, boxes, speed, max_alt, tol=1.5):
    sim = Sim(kind, start, speed, boxes)
    nav = avoid.AvoidNav(BoxSensor(boxes), sim.pose, sim.send,
                         lambda: avoid.profile_for(vclass),
                         brake_fn=sim.brake if kind != "plane" else None,
                         max_alt_m=max_alt, log=lambda s: None, clock=sim.clock, sleep=sim.sleep)
    ok = nav.goto(goal_enu[1], goal_enu[0], goal_enu[2], tol_m=tol, timeout_s=900)
    return ok, sim, nav


def min_clearance(track, boxes):
    best = math.inf
    for p in track:
        for b in boxes:
            q = np.clip(p, b.lo, b.hi)
            best = min(best, float(np.linalg.norm(p - q)))
    return best


def test_copter_goes_round_a_tall_wall():
    wall = [Box(20, -15, 24, 15, 60)]              # taller than the 20 m limit
    ok, sim, nav = run("copter", "quadcopter", (0, 0, 10), (45, 0, 10), wall, 3.0, 20.0)
    assert ok and not sim.hit
    assert min_clearance(sim.track, wall) > 1.0
    assert nav.stats.routed > 0


def test_copter_climbs_over_a_long_low_wall():
    wall = [Box(20, -200, 24, 200, 8)]             # 400 m long, 8 m high
    ok, sim, nav = run("copter", "quadcopter", (0, 0, 5), (45, 0, 5), wall, 3.0, 20.0)
    assert ok and not sim.hit
    assert nav.stats.climbs > 0 and nav.stats.max_alt_m > 10.0


def test_copter_straight_when_clear():
    ok, sim, nav = run("copter", "quadcopter", (0, 0, 10), (30, 5, 10), [], 3.0, 20.0)
    assert ok and nav.stats.routed == 0 and nav.stats.climbs == 0


def test_rover_drives_round_a_block():
    block = [Box(10, -6, 16, 6, 10)]
    ok, sim, nav = run("rover", "rover", (0, 0, 0), (28, 0, 0), block, 1.5, 0.0, tol=1.0)
    assert ok and not sim.hit
    assert min_clearance(sim.track, block) > 0.5


def test_plane_climbs_over_a_low_block():
    block = [Box(400, -300, 500, 300, 60)]
    ok, sim, nav = run("plane", "fixedwing", (0, 0, 50), (900, 0, 50), block, 18.0, 120.0, tol=60)
    assert ok and not sim.hit
    assert nav.stats.climbs > 0 and nav.stats.max_alt_m >= 80.0


def test_plane_turns_round_a_tower_too_tall_to_climb():
    tower = [Box(500, -40, 560, 40, 400)]
    ok, sim, nav = run("plane", "fixedwing", (0, 0, 80), (1100, 0, 80), tower, 18.0, 120.0, tol=60)
    assert ok and not sim.hit
    assert min_clearance(sim.track, tower) > 10.0


def test_plan_2d_none_when_walled_in():
    pts = []
    for a in np.linspace(0, 2 * math.pi, 200):
        pts.append((10 * math.cos(a), 10 * math.sin(a)))
    assert avoid.plan_2d(np.array(pts), (0, 0), (30, 0), 1.0, 1.0, 20.0) is None


def test_profiles_cover_every_vehicle():
    for v in ("quadcopter", "rover", "fixedwing", "vtol"):
        assert avoid.profile_for(v).name == v
    assert avoid.profile_for("vtol", hovering=True).can_stop


def _towers(seed, n, xr, yr, wr, hr):
    rng = np.random.default_rng(seed)
    boxes = []
    for _ in range(n):
        x, y, w = rng.uniform(*xr), rng.uniform(*yr), rng.uniform(*wr)
        boxes.append(Box(x, y, x + w, y + w, rng.uniform(*hr)))
    return boxes


@pytest.mark.parametrize("seed", [1])
def test_plane_crosses_a_random_city(seed):
    # Towers 20-200 m, many over the 120 m limit: it must climb over some and turn
    # round others without ever flipping sides (seed 1 hit a tower when it did).
    rng = np.random.default_rng(seed)
    boxes = []
    for _ in range(40):
        x, y, w = rng.uniform(150, 1100), rng.uniform(-400, 400), rng.uniform(20, 60)
        h = rng.choice([rng.uniform(20, 90), rng.uniform(90, 200)], p=[0.7, 0.3])
        boxes.append(Box(x, y, x + w, y + w, h))
    ok, sim, nav = run("plane", "fixedwing", (0, 0, 50), (1300, 0, 50), boxes, 20.0, 120.0, tol=85)
    assert ok and not sim.hit
    assert min_clearance(sim.track, boxes) > 10.0


@pytest.mark.parametrize("kind,vclass,z", [("copter", "quadcopter", 10.0), ("rover", "rover", 0.0)])
def test_ground_and_copter_cross_random_blocks(kind, vclass, z):
    boxes = [b for b in _towers(105, 25, (10, 110), (-40, 40), (5, 15), (5, 60))
             if not b.inside(np.array([0.0, 0.0, 0.0]), pad=8) and
             not b.inside(np.array([130.0, 0.0, 0.0]), pad=10)]
    ok, sim, nav = run(kind, vclass, (0, 0, z), (130, 0, z), boxes, 3.0, 20.0)
    assert ok and not sim.hit
    assert min_clearance(sim.track, boxes) > 0.5
