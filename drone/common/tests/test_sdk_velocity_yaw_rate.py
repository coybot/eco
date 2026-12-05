"""drone_sdk._set_velocity_yaw_rate: the setpoint follow-me turns with.

set_velocity()'s type_mask ignores yaw AND yaw rate, so a follow on hardware could
never turn. This checks the new setpoint reaches the flight controller in the form
ArduCopter 4.7.1 GUIDED acts on (GCS_MAVLINK_Copter::handle_message_set_position_
target_local_ned): BODY_NED, position/acceleration/yaw ignored, velocity and yaw
rate used, yaw rate in rad/s; limits clamped; PX4 and a pilot takeover refused.
The SITL check (heading really changes at the commanded rate) is in
drone/sim/detect_track/sitl_yaw_rate_check.py.

Run: python3 -m pytest drone/common/tests/test_sdk_velocity_yaw_rate.py -v
"""
import math
import sys
from pathlib import Path

import pytest
from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import drone_sdk  # noqa: E402

M = mavutil.mavlink


class _Mav:
    def __init__(self):
        self.sent = []

    def set_position_target_local_ned_send(self, *a):
        self.sent.append(a)


class _Conn:
    def __init__(self):
        self.mav = _Mav()


@pytest.fixture
def link(monkeypatch):
    conn = _Conn()
    monkeypatch.setattr(drone_sdk, "_connect", lambda *a, **k: conn)
    monkeypatch.setattr(drone_sdk, "_connect_locked", lambda: conn)
    monkeypatch.setattr(drone_sdk, "_pilot_refuses", lambda what: False)
    monkeypatch.setattr(drone_sdk, "_autopilot", M.MAV_AUTOPILOT_ARDUPILOTMEGA)
    return conn.mav


def test_mask_uses_velocity_and_yaw_rate_only():
    mask = drone_sdk.VELOCITY_YAW_RATE_MASK
    assert mask & M.POSITION_TARGET_TYPEMASK_X_IGNORE and mask & M.POSITION_TARGET_TYPEMASK_Y_IGNORE \
        and mask & M.POSITION_TARGET_TYPEMASK_Z_IGNORE
    assert not mask & (M.POSITION_TARGET_TYPEMASK_VX_IGNORE | M.POSITION_TARGET_TYPEMASK_VY_IGNORE
                       | M.POSITION_TARGET_TYPEMASK_VZ_IGNORE)
    assert mask & M.POSITION_TARGET_TYPEMASK_AX_IGNORE and mask & M.POSITION_TARGET_TYPEMASK_AY_IGNORE \
        and mask & M.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    assert not mask & M.POSITION_TARGET_TYPEMASK_FORCE_SET
    assert mask & M.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    assert not mask & M.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE


def test_sends_body_frame_velocity_and_yaw_rate_in_rad_per_s(link):
    assert drone_sdk._set_velocity_yaw_rate(1.5, -0.5, 0.25, 30.0) is True
    (a,) = link.sent
    assert a[3] == M.MAV_FRAME_BODY_NED
    assert a[4] == drone_sdk.VELOCITY_YAW_RATE_MASK
    assert a[8:11] == (1.5, -0.5, 0.25)
    assert a[15] == pytest.approx(math.radians(30.0))


def test_limits_are_clamped(link):
    drone_sdk._set_velocity_yaw_rate(99, -99, 99, -500)
    (a,) = link.sent
    assert a[8:11] == (drone_sdk.MAX_VELOCITY, -drone_sdk.MAX_VELOCITY, drone_sdk.MAX_VELOCITY)
    assert a[15] == pytest.approx(-math.radians(drone_sdk.MAX_YAW_RATE))


def test_refused_on_px4(link, monkeypatch):
    monkeypatch.setattr(drone_sdk, "_autopilot", M.MAV_AUTOPILOT_PX4)
    assert drone_sdk._set_velocity_yaw_rate(1, 0, 0, 10) is False
    assert link.sent == []


def test_refused_when_the_pilot_has_it(link, monkeypatch):
    monkeypatch.setattr(drone_sdk, "_pilot_refuses", lambda what: True)
    assert drone_sdk._set_velocity_yaw_rate(1, 0, 0, 10) is False
    assert link.sent == []


def test_internal_not_in_the_llm_prompt():
    """Internal on purpose: mission code has set_velocity()/set_yaw(); this one is
    for continuous controllers. Keep it out of the planner's SDK description."""
    handler = Path(__file__).resolve().parents[3] / "aws" / "src" / "handler.py"
    if handler.exists():
        assert "_set_velocity_yaw_rate" not in handler.read_text()
