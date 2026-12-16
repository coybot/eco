"""HardwareBackend with avoidance on: goto() flies round a wall through the SDK's
own position commands, for a copter (ArduPilot and PX4) and a fixed-wing.

The SDKs are fakes that turn each (lat, lon, alt) target back into the box
world's local frame and hand it to the simple vehicle model from test_avoid.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from backends import HardwareBackend  # noqa: E402
from test_avoid import Box, BoxSensor, Sim, min_clearance  # noqa: E402

ORIGIN = (-35.0, 149.0)
M = 111320.0


def to_local(lat, lon):
    return (lat - ORIGIN[0]) * M, (lon - ORIGIN[1]) * M * math.cos(math.radians(ORIGIN[0]))


class FakeCopterSdk:
    MAX_ALTITUDE = 20.0
    _vehicle_family = "copter"

    def __init__(self, sim, px4=False):
        self.sim, self.px4 = sim, px4
        self.gotos = 0
        self.holds = 0

    def _is_px4(self):
        return self.px4

    def _offset_origin(self):
        return ORIGIN

    def get_local_pose(self):
        return self.sim.pose()

    def goto(self, lat, lon, alt, max_alt=MAX_ALTITUDE, yaw_deg=None):
        n, e = to_local(lat, lon)
        self.sim.send(n, e, min(alt, max_alt))
        self.gotos += 1

    def goto_offset(self, *a, **k):          # present: the SDK flies offsets itself
        raise AssertionError("avoidance must not use the blocking goto_offset")

    def hold_here(self, brake_first=True):
        self.holds += 1
        self.sim.brake()
        return True

    def _fresh_position(self, timeout=2.0):
        e, n, u, _ = self.sim.pose()
        return ORIGIN[0] + n / M, ORIGIN[1] + e / (M * math.cos(math.radians(ORIGIN[0]))), u

    def _send_position_target(self, lat, lon, alt, yaw_deg=None):
        n, e = to_local(lat, lon)
        self.sim.send(n, e, alt)


class FakePlaneSdk:
    MAX_ALTITUDE = 120.0
    DEFAULT_LOITER_RADIUS = 60.0
    NEEDS_APPROACH_HEADING = True

    def __init__(self, sim):
        self.sim = sim

    def get_position(self):
        e, n, u, _ = self.sim.pose()
        return ORIGIN[0] + n / M, ORIGIN[1] + e / (M * math.cos(math.radians(ORIGIN[0]))), u

    def get_attitude(self):
        return 0.0, 0.0, 0.0

    def goto(self, lat, lon, alt, max_alt=20.0):
        n, e = to_local(lat, lon)
        self.sim.send(n, e, min(alt, max_alt))
        return True


def _sim_clock(be, sim):
    be._avoid.clock = sim.clock
    be._avoid.sleep = sim.sleep
    be._avoid.log = lambda s: None


def _copter(px4):
    wall = [Box(20, -15, 24, 15, 60)]
    sim = Sim("copter", (0, 0, 10), 3.0, wall)
    sdk = FakeCopterSdk(sim, px4=px4)
    be = HardwareBackend(drone_sdk=sdk, vehicle_class="quadcopter", avoid_sensor=BoxSensor(wall))
    _sim_clock(be, sim)
    ok = be.goto(0.0, 45.0, 10.0, timeout_s=900)
    return ok, sim, sdk, wall


def test_copter_ardupilot_goto_goes_round():
    ok, sim, sdk, wall = _copter(px4=False)
    assert ok and not sim.hit and min_clearance(sim.track, wall) > 1.0
    assert sdk.gotos > 1                     # short legs, not one straight target


def test_copter_px4_goto_goes_round():
    ok, sim, sdk, wall = _copter(px4=True)
    assert ok and not sim.hit and min_clearance(sim.track, wall) > 1.0
    assert sdk.holds == 0                    # PX4 has no BRAKE mode: never asked for it


def test_plane_goto_climbs_over():
    block = [Box(400, -100, 500, 100, 60)]
    sim = Sim("plane", (0, 0, 50), 18.0, block)
    be = HardwareBackend(vehicle_class="fixedwing", plane_sdk=FakePlaneSdk(sim),
                         avoid_sensor=BoxSensor(block))
    _sim_clock(be, sim)
    ok = be.goto(0.0, 900.0, 50.0, timeout_s=900)
    assert ok and not sim.hit
    assert max(p[2] for p in sim.track) > 80.0


def test_avoidance_off_keeps_old_path():
    wall = [Box(20, -15, 24, 15, 60)]
    sim = Sim("copter", (0, 0, 10), 3.0, wall)

    class Sdk(FakeCopterSdk):
        def goto_offset(self, n, e, alt, **kw):
            self.offset_call = (n, e, alt, kw)
            return True

    sdk = Sdk(sim)
    be = HardwareBackend(drone_sdk=sdk, vehicle_class="quadcopter")
    assert be.goto(1.0, 2.0, 3.0) is True
    assert sdk.offset_call == (1.0, 2.0, 3.0, {})
    assert be.goto(1.0, 2.0, 3.0, timeout_s=9.0, tol_m=2.0) is True
    assert sdk.offset_call[3] == {"timeout_s": 9.0, "tol_m": 2.0}


def test_drive_climb_is_up_on_a_copter():
    """drive(climb=+5) must not become a 5 m/s descent: set_velocity's vz is down."""
    sent = []

    class Sdk:
        def set_velocity(self, vx, vy, vz):
            sent.append((vx, vy, vz))

    be = HardwareBackend.__new__(HardwareBackend)
    be._sdk = Sdk()
    be._is_fixedwing = lambda: False
    be.drive(3.0, 0.0, climb=5.0)
    assert sent == [(3.0, 0.0, -5.0)]
