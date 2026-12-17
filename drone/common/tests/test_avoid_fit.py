"""Avoidance fitted to the vehicle (avoid.plan_for_host): rules from a detected
HostProfile, then flights in the box world with realistic kit: a forward-only
depth camera that must face its way, and a plane that knows a tower only from a map."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import avoid  # noqa: E402
import host_profile as hp  # noqa: E402
from test_avoid import Box, BoxSensor, Sim, min_clearance  # noqa: E402


def host(vehicle, sensors=(), maps=(), **facts):
    p = hp.HostProfile(vehicle=hp.Fact(vehicle, "test"))
    for k, v in facts.items():
        setattr(p, k, hp.Fact(v, "test"))
    p.sensors = list(sensors)
    p.maps = [hp.MapData(k, f"/maps/{k}") for k in maps]
    return p


D435 = hp.Sensor("depth_camera", "D435i", az_deg=0, el_deg=0, hfov_deg=87, vfov_deg=58,
                 min_range_m=0.3, max_range_m=10.0, source="test")
LIDAR = hp.Sensor("lidar_2d", "RPLidar", az_deg=0, el_deg=0, hfov_deg=360, max_range_m=12.0,
                  source="test")
RADAR = hp.Sensor("radar", "radar", az_deg=0, el_deg=0, hfov_deg=120, vfov_deg=30,
                  max_range_m=250.0, source="test")
DOWN_RF = hp.Sensor("rangefinder", "lidar-lite", az_deg=0, el_deg=-90, max_range_m=40.0,
                    source="test")


# ---------------------------------------------------------------- the rules
def test_copter_with_a_forward_camera_slows_and_faces_its_way():
    plan = avoid.plan_for_host(host("copter", [D435], cruise_speed_mps=10.0))
    assert plan.strategy == "sensors" and plan.can_fly
    assert plan.face_travel and not plan.covers_all_round
    assert plan.speed_cap_mps == pytest.approx(avoid.stop_speed(10.0, 3.0, 2.0))
    assert 3.5 < plan.speed_cap_mps < 5.0                 # stops inside 10 m
    assert plan.profile.max_range_m == 10.0 and plan.profile.lookahead_m == 7.0
    v = plan.speed_cap_mps                                # the stop really fits
    assert v * avoid.REACTION_S + v * v / (2 * 2.0) <= 10.0 - 3.0 + 1e-9


def test_rover_with_an_all_round_lidar_does_not_need_to_turn():
    plan = avoid.plan_for_host(host("rover", [LIDAR]), "rover")
    assert plan.covers_all_round and not plan.face_travel
    assert plan.profile.max_range_m == 12.0


def test_a_downward_rangefinder_is_not_an_obstacle_sensor():
    plan = avoid.plan_for_host(host("copter", [DOWN_RF]))
    assert plan.strategy == "none" and not plan.can_fly


def test_plane_uses_its_own_turn_and_climb():
    h = host("plane", [RADAR], cruise_speed_mps=25.0, bank_limit_deg=40.0, climb_rate_mps=4.0)
    plan = avoid.plan_for_host(h)
    assert plan.profile.turn_radius_m == pytest.approx(h.turn_radius_m)
    assert plan.profile.climb_gradient == pytest.approx(0.8 * 4.0 / 25.0)
    assert not plan.face_travel and plan.warnings == ()


def test_plane_with_a_short_sensor_and_no_map_is_warned():
    short = hp.Sensor("depth_camera", "D455", az_deg=0, el_deg=0, hfov_deg=87, vfov_deg=58,
                      max_range_m=20.0, source="test")
    plan = avoid.plan_for_host(host("plane", [short], cruise_speed_mps=22.0, bank_limit_deg=45.0))
    assert any("needs" in w and "map" in w for w in plan.warnings)
    with_map = avoid.plan_for_host(host("plane", [short], ["buildings"],
                                        cruise_speed_mps=22.0, bank_limit_deg=45.0))
    assert with_map.strategy == "sensors+map" and not any("needs" in w for w in with_map.warnings)


def test_map_only_and_nothing_at_all():
    m = avoid.plan_for_host(host("plane", maps=["buildings"]))
    assert m.strategy == "map" and m.can_fly
    assert any("not on the map" in w for w in m.warnings)
    none = avoid.plan_for_host(host("copter"))
    assert none.strategy == "none" and not none.can_fly
    assert "NOT ENABLED" in none.describe()


def test_camera_with_unknown_pointing_is_not_trusted():
    loose = hp.Sensor("depth_camera", "OAK-D", hfov_deg=73, max_range_m=12.0, source="test")
    plan = avoid.plan_for_host(host("copter", [loose]))
    assert plan.strategy == "none"
    assert any("pointing direction is unknown" in w for w in plan.warnings)


def test_vtol_hovering_and_wingborne_differ():
    h = host("vtol", [RADAR, D435], cruise_speed_mps=20.0, bank_limit_deg=45.0)
    wing = avoid.plan_for_host(h, "vtol", hovering=False)
    hover = avoid.plan_for_host(h, "vtol", hovering=True)
    assert wing.profile.turn_radius_m > 0 and wing.speed_cap_mps is None
    assert hover.profile.turn_radius_m == 0 and hover.speed_cap_mps is not None


# ---------------------------------------------------------------- flights
class FacingSim(Sim):
    """Copter that turns to a commanded heading (90 deg/s) and flies at `speed`."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.yaw_enu = 0.0
        self.want_yaw = None

    def pose(self):           # compass yaw, as backends report it
        return (self.p[0], self.p[1], self.p[2], math.radians(90.0 - math.degrees(self.yaw_enu)))

    def send(self, n, e, u, heading_deg=None):
        if heading_deg is not None:
            self.want_yaw = math.radians(90.0 - heading_deg)
        return super().send(n, e, u)

    def _move(self, dt):
        if self.want_yaw is not None:
            err = (self.want_yaw - self.yaw_enu + math.pi) % (2 * math.pi) - math.pi
            self.yaw_enu += max(-math.pi / 2 * dt, min(math.pi / 2 * dt, err))
        super()._move(dt)


class FovSensor(BoxSensor):
    """Sees only inside hfov x vfov around the vehicle's heading, up to range_m."""

    def __init__(self, boxes, sim, hfov, vfov, range_m):
        super().__init__(boxes)
        self.sim, self.hfov, self.vfov, self.range_m = sim, hfov, vfov, range_m

    def scan(self, pose, az_deg, el_deg, max_range):
        r = super().scan(pose, az_deg, el_deg, min(max_range, self.range_m))
        yaw = math.degrees(self.sim.yaw_enu)
        for j, a in enumerate(az_deg):
            if abs((a - yaw + 180) % 360 - 180) > self.hfov / 2:
                r[:, j] = np.nan
        for i, e in enumerate(el_deg):
            if abs(e) > self.vfov / 2:
                r[i, :] = np.nan
        return r


def _fly_copter(face):
    wall = [Box(20, -12, 24, 12, 60)]
    start, goal = (0, 0, 10), (45, 0, 10)
    sim = FacingSim("copter", start, 0.0, wall)
    plan = avoid.plan_for_host(host("copter", [D435]))
    sim.speed = plan.speed_cap_mps
    sensor = FovSensor(wall, sim, 87, 58, 10.0)
    nav = avoid.AvoidNav(sensor, sim.pose, sim.send, lambda: plan.profile, brake_fn=sim.brake,
                         max_alt_m=20.0, log=lambda s: None, clock=sim.clock, sleep=sim.sleep,
                         face_travel=face, view_half_deg=plan.view_half_deg if face else None)
    # Start facing away from the goal: a forward camera then sees nothing ahead.
    sim.yaw_enu = math.pi
    ok = nav.goto(goal[1], goal[0], goal[2], tol_m=1.5, timeout_s=300)
    return ok, sim, wall


def test_forward_camera_copter_goes_round_when_it_faces_its_way():
    ok, sim, wall = _fly_copter(face=True)
    assert ok and not sim.hit
    assert min_clearance(sim.track, wall) > 1.5


def test_forward_camera_copter_facing_backwards_hits_the_wall():
    """The reason for face_travel: the same kit, never turning, flies blind."""
    ok, sim, wall = _fly_copter(face=False)
    assert sim.hit


def test_plane_avoids_a_tower_it_knows_only_from_a_map():
    tower = [Box(300, -40, 360, 40, 400)]
    pts = np.array([(x, y, 400.0) for x in range(300, 361, 5) for y in range(-40, 41, 5)], float)
    plan = avoid.plan_for_host(host("plane", maps=["buildings"], cruise_speed_mps=20.0,
                                    bank_limit_deg=40.0))

    class Blind:
        def scan(self, pose, az, el, rmax):
            return np.full((len(el), len(az)), np.nan)

    def fly(known):
        sim = Sim("plane", (0, 0, 60), 20.0, tower)
        nav = avoid.AvoidNav(Blind(), sim.pose, sim.send, lambda: plan.profile, max_alt_m=120.0,
                             log=lambda s: None, clock=sim.clock, sleep=sim.sleep,
                             known_obstacles=known)
        ok = nav.goto(0, 700, 60, tol_m=60, timeout_s=600)
        return ok, sim

    ok, sim = fly(pts)
    assert ok and not sim.hit and min_clearance(sim.track, tower) > 10
    _, blind = fly(None)
    assert blind.hit


FWD_CAM = hp.Sensor("camera", "USB camera", az_deg=0, el_deg=0, hfov_deg=70, vfov_deg=50,
                    source="config")
DOWN_CAM = hp.Sensor("camera", "survey camera", az_deg=0, el_deg=-90, hfov_deg=70, source="config")


def test_a_forward_camera_alone_means_looming_and_slow():
    plan = avoid.plan_for_host(host("copter", [FWD_CAM, DOWN_CAM]))
    assert plan.strategy == "camera (looming)" and plan.can_fly
    assert plan.speed_cap_mps == avoid.LOOMING_SPEED_MPS and plan.face_travel
    assert plan.view_half_deg == 35.0
    assert any("single camera" in w for w in plan.warnings)
    down_only = avoid.plan_for_host(host("copter", [DOWN_CAM]))
    assert down_only.strategy == "none"
    plane = avoid.plan_for_host(host("plane", [FWD_CAM], cruise_speed_mps=20.0, bank_limit_deg=40.0))
    assert any("camera alone" in w for w in plane.warnings)


def test_copter_too_close_to_a_wall_backs_off_first():
    wall = [Box(5, -10, 8, 10, 60)]
    sim = FacingSim("copter", (4.0, 0, 10), 2.0, wall)       # 1 m from the wall, facing it
    plan = avoid.plan_for_host(host("copter", [D435]))
    nav = avoid.AvoidNav(FovSensor(wall, sim, 87, 58, 10.0), sim.pose, sim.send, lambda: plan.profile,
                         brake_fn=sim.brake, max_alt_m=20.0, log=lambda s: None, clock=sim.clock,
                         sleep=sim.sleep, face_travel=True, view_half_deg=plan.view_half_deg)
    sim.yaw_enu = 0.0
    nav.step((4.0, 30.0, 10.0), plan.profile)                 # sees the wall
    assert nav.step((4.0, 30.0, 10.0), plan.profile) == "back_off"
    assert sim.cmd[0] < 4.0                                    # away from the wall (west)
    ok = nav.goto(30.0, 4.0, 10.0, tol_m=1.5, timeout_s=200)
    assert ok and not sim.hit and nav.stats.backoffs >= 1


def test_a_wall_whose_top_was_not_looked_at_is_not_low():
    """Rays: el 0 hits at 50 m; el 15 (the sensor's top edge) hits too; el 30 not
    looked at. The wall may be any height: it must not come out as climbable."""
    el, az = [0.0, 15.0, 30.0], [0.0]
    looked_over = np.array([[50.0], [51.8], [np.inf]])     # el 30 looked: passes over
    unseen = np.array([[50.0], [51.8], [np.nan]])          # el 30 outside the view
    a = avoid.roof_bounds((0, 0, 100), az, el, looked_over, cap_m=25)
    b = avoid.roof_bounds((0, 0, 100), az, el, unseen, cap_m=25)
    assert a[:, 2].max() < 140                              # bounded by the ray that passed over
    assert b[:, 2].max() >= avoid.UNKNOWN_TOP_M


def test_copter_that_overshot_into_a_wall_goes_back_the_way_it_came():
    """Inside a wall, the nearest seen face is behind it; stepping away from that
    face goes deeper. It must return to the last clear place instead."""
    wall = [Box(10, -10, 14, 10, 60)]
    sim = FacingSim("copter", (0.0, 0, 10), 2.0, wall)
    plan = avoid.plan_for_host(host("copter", [D435]))
    nav = avoid.AvoidNav(FovSensor(wall, sim, 87, 58, 10.0), sim.pose, sim.send, lambda: plan.profile,
                         brake_fn=sim.brake, max_alt_m=20.0, log=lambda s: None, clock=sim.clock,
                         sleep=sim.sleep, face_travel=True, view_half_deg=plan.view_half_deg)
    sim.yaw_enu = 0.0
    nav.step((40.0, 0.0, 10.0), plan.profile)          # sees the face at x=10, remembers x=0 as clear
    sim.p = np.array([10.8, 0.0, 10.0])                 # overshoot: 0.8 m inside the wall
    assert nav.step((40.0, 0.0, 10.0), plan.profile) == "back_off"
    assert sim.cmd[0] < 10.0                             # back out the way it came, not deeper


def test_plane_plans_with_the_turn_it_is_seen_to_fly():
    """The bank limit said 23 m; the autopilot really turned about 57 m. Circling
    while its point lies behind it, the plane learns the wider turn."""
    plan = avoid.plan_for_host(host("plane", [RADAR], cruise_speed_mps=20.0, bank_limit_deg=65.0))
    prof = plan.profile
    assert prof.turn_radius_m < 25.0 and prof.turn_speed_mps == 20.0
    t = [0.0]
    nav = avoid.AvoidNav(None, lambda: None, lambda *a: True, lambda: prof, log=lambda s: None,
                         clock=lambda: t[0])
    R, v = 57.0, 20.0
    nav._cmd = (-500.0, 0.0, 60.0, "route")           # a point far behind (south)
    r = prof.turn_radius_m
    for k in range(40):
        a = math.pi / 2 + (v / R) * t[0]               # flying north, turning left
        p = (R * math.cos(a - math.pi / 2), R * math.sin(a - math.pi / 2) + 100.0, 60.0)
        if math.cos(a) < 0.5 and math.sin(a) > -0.5:   # only while the point is off its nose
            r = nav._turn_radius(p, prof, (v * math.cos(a), v * math.sin(a), 0.0))
        t[0] += 0.5
    assert nav.stats.turn_radius_m == pytest.approx(R, rel=0.05)
    assert r == pytest.approx(R, rel=0.05)


def test_plane_flying_faster_than_cruise_plans_a_wider_turn():
    plan = avoid.plan_for_host(host("plane", [RADAR], cruise_speed_mps=20.0, bank_limit_deg=45.0))
    nav = avoid.AvoidNav(None, lambda: None, lambda *a: True, lambda: plan.profile, log=lambda s: None)
    r = nav._turn_radius((0, 0, 60), plan.profile, (0.0, 30.0, 0.0))
    assert r == pytest.approx(plan.profile.turn_radius_m * (30.0 / 20.0) ** 2)


def test_vehicle_that_never_turns_on_command_still_gets_there():
    """An ArduPilot VTOL hovering in GUIDED ignores the heading: asked to turn and
    look, it sat still for 42 min. It now gives up asking and moves on."""
    wall = [Box(30, 20, 34, 40, 60)]                     # off to the side, not in the way
    sim = FacingSim("copter", (0, 0, 10), 0.0, wall)
    plan = avoid.plan_for_host(host("copter", [D435]))
    sim.speed = plan.speed_cap_mps
    sim.send = lambda n, e, u, heading_deg=None: Sim.send(sim, n, e, u)   # heading ignored
    sim.yaw_enu = math.pi                                # facing away from the goal
    logs = []
    nav = avoid.AvoidNav(FovSensor(wall, sim, 87, 58, 10.0), sim.pose, sim.send,
                         lambda: plan.profile, brake_fn=sim.brake, max_alt_m=20.0, log=logs.append,
                         clock=sim.clock, sleep=sim.sleep, face_travel=True,
                         view_half_deg=plan.view_half_deg)
    ok = nav.goto(0, 45, 10, tol_m=1.5, timeout_s=120)
    assert ok and not sim.hit
    assert nav.turns_on_command is False
    assert any("did not turn on command" in s for s in logs)


class CarSim(Sim):
    """A car-steered rover: forward only toward its point, turning no tighter
    than R; reverse() backs it straight up."""

    def __init__(self, start, speed, boxes, R, yaw_enu):
        super().__init__("rover", start, speed, boxes)
        self.R, self.yaw_enu, self.rev_until = R, yaw_enu, -1.0

    def pose(self):
        return (self.p[0], self.p[1], self.p[2], math.radians(90.0 - math.degrees(self.yaw_enu)))

    def send(self, n, e, u, *a):
        self.rev_until = -1.0
        return super().send(n, e, u)

    def brake(self):
        self.cmd, self.rev_until = None, -1.0

    def reverse(self, speed):
        self.cmd, self.rev_until, self.rev_speed = None, self.t + 1.0, speed
        return True

    def _move(self, dt):
        if self.t < self.rev_until:
            self.p[:2] -= self.rev_speed * dt * np.array([math.cos(self.yaw_enu), math.sin(self.yaw_enu)])
        elif self.cmd is not None and np.linalg.norm(self.cmd[:2] - self.p[:2]) > 0.3:
            d = self.cmd[:2] - self.p[:2]
            err = (math.atan2(d[1], d[0]) - self.yaw_enu + math.pi) % (2 * math.pi) - math.pi
            step = self.speed * dt
            self.yaw_enu += max(-step / self.R, min(step / self.R, err))
            self.p[:2] += step * np.array([math.cos(self.yaw_enu), math.sin(self.yaw_enu)])
        for b in self.boxes:
            if b.inside(self.p):
                self.hit = True
        self.track.append(self.p.copy())


def test_car_steered_rover_backs_up_for_room_to_turn():
    """Stopped 2 m short of a wall with its goal round the side: rolling forward
    to turn would take it into the wall, so it backs up first."""
    wall = [Box(4.0, -10.0, 5.0, 6.0, 3.0)]
    plan = avoid.plan_for_host(host("rover", [LIDAR], steering="car", min_turn_radius_m=2.0))
    assert plan.profile.turn_radius_m == 2.0 and "reverses" in plan.describe()
    sim = CarSim((2.0, 0.0, 0.0), 1.5, wall, R=2.0, yaw_enu=0.0)
    logs = []
    nav = avoid.AvoidNav(BoxSensor(wall), sim.pose, sim.send, lambda: plan.profile, brake_fn=sim.brake,
                         log=logs.append, clock=sim.clock, sleep=sim.sleep, reverse_fn=sim.reverse)
    ok = nav.goto(0.0, 12.0, 0.0, tol_m=1.5, timeout_s=200)
    assert ok and not sim.hit
    assert nav.stats.reverses > 0 and any("AVOID reverse" in s for s in logs)
    # Without backing up it scraped past at 5 cm.
    assert min_clearance(sim.track, wall) > 1.0


def test_rover_that_cannot_reverse_stops_asking():
    wall = [Box(4.0, -10.0, 5.0, 6.0, 3.0)]
    plan = avoid.plan_for_host(host("rover", [LIDAR], steering="car", min_turn_radius_m=2.0))
    sim = CarSim((2.0, 0.0, 0.0), 1.5, wall, R=2.0, yaw_enu=0.0)
    logs = []
    nav = avoid.AvoidNav(BoxSensor(wall), sim.pose, sim.send, lambda: plan.profile, brake_fn=sim.brake,
                         log=logs.append, clock=sim.clock, sleep=sim.sleep, reverse_fn=lambda v: False)
    assert nav.goto(0.0, 12.0, 0.0, tol_m=1.5, timeout_s=200)
    assert nav.reverse_fn is None and any("cannot be told to reverse" in s for s in logs)


def test_hovering_vtol_on_ardupilot_gets_targets_within_reach():
    """ArduPlane flies a GUIDED point beyond its loiter radius on the wing: the
    city hover leg was sent 400 m ahead and crossed the city wingborne. With a
    reach, every target sent stays that close and it still gets there."""
    from dataclasses import replace
    start, goal = (0, 0, 10), (80, 0, 10)
    sim = Sim("copter", start, 5.0, [])
    plan = avoid.plan_for_host(host("vtol", [LIDAR], cruise_speed_mps=20.0), "vtol", hovering=True)
    prof = replace(plan.profile, reach_m=10.0)
    far = []

    def send(n, e, u, *hdg):
        p = sim.pose()
        far.append(math.hypot(e - p[0], n - p[1]))
        return sim.send(n, e, u, *hdg)
    nav = avoid.AvoidNav(BoxSensor([]), sim.pose, send, lambda: prof, brake_fn=sim.brake,
                         max_alt_m=20.0, log=lambda s: None, clock=sim.clock, sleep=sim.sleep)
    assert nav.goto(goal[1], goal[0], goal[2], tol_m=1.5, timeout_s=300)
    assert far and max(far) <= 10.0 + 1e-6
    assert len(far) > 4            # crept there target by target


class CoastSim(Sim):
    """Accelerates and stops at 2 m/s^2 (an ArduPlane VTOL in QLOITER), not at once."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.v = np.zeros(3)
        self.sends_while_moving_after_brake = 0
        self._braked = False

    def send(self, n, e, u, *hdg):
        if self._braked and np.linalg.norm(self.v[:2]) > 0.5:
            self.sends_while_moving_after_brake += 1
        self._braked = False
        return super().send(n, e, u)

    def brake(self):
        self.cmd = None
        self._braked = True

    def _move(self, dt):
        want = np.zeros(3)
        if self.cmd is not None:
            d = self.cmd - self.p
            dist = float(np.linalg.norm(d))
            if dist > 0.5:
                want = d / dist * min(self.speed, math.sqrt(2 * 2.0 * dist))
        dv = want - self.v
        n = float(np.linalg.norm(dv))
        if n > 2.0 * dt:
            dv *= 2.0 * dt / n
        self.v = self.v + dv
        self.p = self.p + self.v * dt
        for b in self.boxes:
            if b.inside(self.p):
                self.hit = True
        self.track.append(self.p.copy())

    def pose(self):
        return (self.p[0], self.p[1], self.p[2], 0.0)


class ShortSensor(BoxSensor):
    def scan(self, pose, az_deg, el_deg, max_range):
        return super().scan(pose, az_deg, el_deg, min(max_range, 16.0))


def test_a_slow_stopping_vtol_stays_stopped_after_a_brake():
    """The city hover leg braked at 6.4 m/s for a building first seen 16 m off,
    then was sent on the next tick (the speed estimate restarts after a brake)
    while still doing 5.8 m/s, and hit it. It now waits until it has stopped."""
    wall = [Box(30, -40, 34, 40, 60)]
    start, goal = (0, 0, 10), (60, 0, 10)
    sim = CoastSim("copter", start, 6.5, wall)
    prof = avoid.profile_for("vtol", True)
    nav = avoid.AvoidNav(ShortSensor(wall), sim.pose, sim.send, lambda: prof, brake_fn=sim.brake,
                         max_alt_m=20.0, log=lambda s: None, clock=sim.clock, sleep=sim.sleep)
    nav.goto(goal[1], goal[0], goal[2], tol_m=1.5, timeout_s=120)
    assert nav.stats.brakes >= 1
    assert sim.sends_while_moving_after_brake == 0
    assert not sim.hit


def test_a_vehicle_parked_short_of_the_goal_is_sent_the_goal():
    """The city hover leg stopped on a short carrot 2.3 m from the goal and stayed
    there 13 min: the goal itself differed from that carrot by less than the step
    under which a target is not re-sent. Near the vehicle the step is finer."""
    sent = []
    prof = avoid.profile_for("vtol", True)
    nav = avoid.AvoidNav(BoxSensor([]), lambda: (0.0, 0.0, 30.0, 0.0),
                         lambda n, e, u, *h: sent.append((n, e)) or True, lambda: prof,
                         max_alt_m=60.0, log=lambda s: None)
    nav._pose = (1.0, -2.1, 30.0, 0.0)              # parked on the last carrot (east, north)
    nav._speed = 0.0
    nav._cmd = (-2.1, 1.0, 30.0, "direct")
    nav._send(0.0, 0.0, 30.0, "direct", prof)       # the goal, 2.3 m away
    assert sent == [(0.0, 0.0)]
    # Far from the vehicle a small change is still not re-sent (PX4 restarts its
    # speed profile on each new target).
    sent.clear()
    nav._pose = (0.0, -100.0, 30.0, 0.0)
    nav._cmd = (0.0, 1.0, 30.0, "direct")
    nav._send(0.0, 0.0, 30.0, "direct", prof)
    assert sent == []
