"""Every vehicle (copter, plane, VTOL, rover) on both autopilots (ArduPilot, PX4).

Pins the pieces that need no flight controller: which mode table a vehicle uses,
that every mode the SDKs ask for round-trips through PX4's encoding, PX4's typed
parameters, the PX4 branches of plane_sdk / vtol_sdk, the Offboard setpoint
streamer and the L5 actuator on PX4. Flight behaviour is checked in SITL
(sim repo: drone/sim/sitl_vehicle_matrix.py).

Run: cd eco && python3 -m pytest drone/common/tests/test_autopilot_vehicles.py -v
"""
import io
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import drone_sdk  # noqa: E402
import px4_compat as px4  # noqa: E402

PX4, AP = px4.AUTOPILOT_PX4, px4.AUTOPILOT_ARDUPILOT


def custom(main, sub=0):
    return px4.px4_custom_mode(main, sub)


def heartbeat(autopilot, mav_type, custom_mode=0, base_mode=1, system=1, component=1):
    mav = mavlink.MAVLink(io.BytesIO(), srcSystem=system, srcComponent=component)
    msg = mav.heartbeat_encode(mav_type, autopilot, base_mode, custom_mode, 4, 3)
    msg.pack(mav)
    return mavlink.MAVLink(None).parse_char(msg.get_msgbuf())


# --------------------------------------------------------------------------- families
@pytest.mark.parametrize('mav_type,configured,family', [
    (2, None, 'copter'), (13, None, 'copter'), (14, None, 'copter'), (15, None, 'copter'),
    (1, None, 'plane'), (1, 'fixedwing', 'plane'),
    (1, 'vtol', 'vtol'),                  # ArduPlane QuadPlane reporting MAV_TYPE_FIXED_WING
    (20, None, 'vtol'), (21, None, 'vtol'), (22, None, 'vtol'), (23, None, 'vtol'),
    (10, None, 'rover'), (11, None, 'rover'),
    (None, 'rover', 'rover'), (99, None, 'copter'),
])
def test_vehicle_family_from_heartbeat_type(mav_type, configured, family):
    assert px4.vehicle_family(mav_type, configured) == family


# --------------------------------------------------------------------------- PX4 modes
@pytest.mark.parametrize('family,main,sub,logical', [
    ('plane', 4, 2, 'TAKEOFF'), ('plane', 4, 3, 'GUIDED'), ('plane', 4, 4, 'AUTO'),
    ('plane', 4, 5, 'RTL'), ('plane', 4, 6, 'LAND'), ('plane', 7, 0, 'FBWA'),
    ('plane', 2, 0, 'FBWB'), ('plane', 3, 0, 'CRUISE'), ('plane', 1, 0, 'MANUAL'),
    ('vtol', 4, 10, 'TAKEOFF'), ('vtol', 4, 3, 'GUIDED'),
    ('rover', 4, 3, 'GUIDED'), ('rover', 7, 0, 'STEERING'), ('rover', 3, 0, 'POSITION'),
    ('rover', 6, 0, 'GUIDED'),
    ('copter', 4, 2, 'GUIDED'),           # the copter's own takeoff ends in Hold
    ('copter', 3, 1, 'CIRCLE'),           # POSCTL orbit
])
def test_px4_modes_decode_per_family(family, main, sub, logical):
    assert px4.px4_mode_name(custom(main, sub), family) == logical


def _requests(family):
    return list(px4._COMMAND[family]) + [0]


@pytest.mark.parametrize('family', px4.FAMILIES)
def test_every_mode_each_family_asks_for_round_trips(family):
    """Request a mode, decode the heartbeat PX4 then sends: it must be what
    _wait_for_mode waits for, or that mode change times out every time."""
    for logical in _requests(family):
        main, sub = px4.command_mode(logical, family)
        shown = px4.px4_mode_name(custom(main, sub), family)
        assert shown == px4.expected_mode(PX4, logical, family), (family, logical)


def test_rover_hold_and_plane_takeoff_are_commandable_on_px4():
    assert px4.command_mode('HOLD', 'rover') == (4, 3)
    assert px4.command_mode('TAKEOFF', 'plane') == (4, 2)
    assert px4.command_mode('QLAND', 'vtol') == (4, 6)
    assert px4.command_mode('QRTL', 'vtol') == (4, 5)
    assert px4.command_mode('HOLD', 'copter') is None      # not an ArduCopter mode either
    assert px4.command_mode('TAKEOFF', 'rover') is None


def test_mode_zero_is_each_ardupilot_vehicles_own():
    assert px4.expected_mode(AP, 0, 'copter') == 'STABILIZE'
    assert px4.expected_mode(AP, 0, 'plane') == 'MANUAL'
    assert px4.expected_mode(AP, 0, 'rover') == 'MANUAL'
    assert px4.command_mode(0, 'rover') == (1, 0)


def test_set_mode_sends_the_familys_px4_mode():
    sent = []
    conn = SimpleNamespace(target_system=1, target_component=1, mav=SimpleNamespace(
        command_long_send=lambda *a: sent.append(a)))
    assert px4.send_set_mode(conn, 'TAKEOFF', 'plane')
    assert sent[-1][2] == 176 and sent[-1][5:7] == (4, 2)
    assert px4.send_set_mode(conn, 'HOLD', 'rover')
    assert sent[-1][5:7] == (4, 3)
    assert not px4.send_set_mode(conn, 'TAKEOFF', 'rover')


# --------------------------------------------------------------------------- ArduPilot VTOL
@pytest.mark.parametrize('mav_type', [19, 20, 21, 22, 23, 24])
def test_ardupilot_vtol_types_get_arduplane_mode_names(mav_type):
    """pymavlink has no table for MAV_TYPE 22-25: QLOITER read as Mode(19)."""
    assert px4.ardupilot_mode_number(mav_type, 'QLOITER') == 19
    assert px4.ardupilot_mode_number(mav_type, 'QLAND') == 20
    assert px4.ardupilot_mode_number(mav_type, 'GUIDED') == 15
    hb = heartbeat(AP, mav_type, custom_mode=19)
    assert drone_sdk._mode_string(hb) == 'QLOITER'


def test_ardupilot_rover_and_plane_modes_decode_by_type():
    assert drone_sdk._mode_string(heartbeat(AP, 10, custom_mode=4)) == 'HOLD'
    assert drone_sdk._mode_string(heartbeat(AP, 1, custom_mode=13)) == 'TAKEOFF'
    assert drone_sdk._mode_string(heartbeat(AP, 2, custom_mode=4)) == 'GUIDED'


def test_px4_heartbeat_decodes_by_its_own_type(monkeypatch):
    monkeypatch.setattr(drone_sdk, '_vehicle_family', None)
    assert drone_sdk._mode_string(heartbeat(PX4, 1, custom(4, 2))) == 'TAKEOFF'
    assert drone_sdk._mode_string(heartbeat(PX4, 2, custom(4, 2))) == 'GUIDED'
    assert drone_sdk._mode_string(heartbeat(PX4, 10, custom(7, 0))) == 'STEERING'


# --------------------------------------------------------------------------- drone_sdk mode requests
class RecConn:
    target_system, target_component = 1, 1

    def __init__(self):
        self.long, self.modes = [], []
        outer = self

        class Mav:
            def command_long_send(self, *a):
                outer.long.append(a)
        self.mav = Mav()

    def set_mode(self, mode):
        self.modes.append(mode)


def test_request_mode_on_px4_rover_and_the_pilot_watch_knows_the_shown_name(monkeypatch):
    monkeypatch.setattr(drone_sdk, '_autopilot', PX4)
    monkeypatch.setattr(drone_sdk, '_vehicle_family', 'rover')
    seen = {}
    monkeypatch.setattr(drone_sdk._pilot_watch, 'requested', lambda m, t: seen.setdefault(m, t))
    c = RecConn()
    drone_sdk._request_mode(c, 'HOLD')
    assert c.long[-1][2] == 176 and c.long[-1][5:7] == (4, 3)
    # Hold shows as GUIDED: without that the watch called coybot's own change the pilot's.
    assert 'HOLD' in seen and 'GUIDED' in seen


def test_request_mode_on_ardupilot_vtol_goes_by_number(monkeypatch):
    monkeypatch.setattr(drone_sdk, '_autopilot', AP)
    monkeypatch.setattr(drone_sdk, '_vehicle_family', 'vtol')
    monkeypatch.setattr(drone_sdk, '_fc_heartbeat', heartbeat(AP, 22, 0))
    c = RecConn()
    drone_sdk._request_mode(c, 'QLAND')
    assert c.modes == [20]


# --------------------------------------------------------------------------- PX4 parameters
@pytest.mark.parametrize('value,ptype', [(1, 6), (0, 6), (3, 6), (-1, 6), (255, 5), (2.5, 9), (-1.0, 9)])
def test_px4_params_round_trip_bytewise(value, ptype):
    wire = px4.px4_param_encode(value, ptype)
    assert px4.px4_param_decode(wire, ptype) == pytest.approx(float(value))


def test_a_px4_int_param_is_not_written_as_a_float():
    # 1 as REAL32 is 0x3f800000 = 1065353216 when PX4 reads it as an INT32.
    assert px4.px4_param_decode(1.0, 6) == 1065353216.0
    assert px4.px4_param_encode(1, 6) != 1.0


# --------------------------------------------------------------------------- PX4 geometry helpers
def test_wind_cov_is_turned_into_direction_from():
    # Air moving south (wind_x -5): the wind blows FROM the north.
    d, s = px4.wind_from_cov(SimpleNamespace(wind_x=-5.0, wind_y=0.0))
    assert d == pytest.approx(0.0) and s == pytest.approx(5.0)
    d, _ = px4.wind_from_cov(SimpleNamespace(wind_x=0.0, wind_y=-3.0))   # moving west: from east
    assert d == pytest.approx(90.0)
    assert px4.wind_from_cov(SimpleNamespace(wind_x=float('nan'), wind_y=0.0)) is None


def test_body_velocity_turns_with_the_heading():
    n, e = px4.body_to_local_ned(1.0, 0.0, math.radians(90))     # facing east, forward
    assert (n, e) == pytest.approx((0.0, 1.0), abs=1e-9)
    n, e = px4.body_to_local_ned(0.0, 1.0, 0.0)                  # facing north, right
    assert (n, e) == pytest.approx((0.0, 1.0), abs=1e-9)


def test_fixedwing_approach_starts_far_enough_back_for_fw_lnd_ang():
    back = px4.fixedwing_land_backoff_m(30.0, 5.0)
    assert math.degrees(math.atan2(30.0, back)) < 5.0
    assert px4.fixedwing_land_backoff_m(5.0, 30.0) == 150.0     # never closer than the old 150 m


def test_orbit_sign_is_direction():
    sent = []
    conn = SimpleNamespace(target_system=1, target_component=1, mav=SimpleNamespace(
        command_int_send=lambda *a: sent.append(a)))
    px4.send_orbit(conn, 37.0, -122.0, 100.0, 60.0, clockwise=False)
    a = sent[-1]
    assert a[3] == 34 and a[6] == -60.0 and (a[10], a[11], a[12]) == (370000000, -1220000000, 100.0)


# --------------------------------------------------------------------------- Offboard streamer
class StreamConn(RecConn):
    def __init__(self):
        super().__init__()
        self.local = []
        outer = self
        mav = self.mav

        def sp(*a):
            outer.local.append(a)
        mav.set_position_target_local_ned_send = sp


def test_px4_velocity_streams_requests_offboard_then_returns_to_hold(monkeypatch):
    c = StreamConn()
    state = {'mode': custom(4, 3)}
    monkeypatch.setattr(drone_sdk, '_autopilot', PX4)
    monkeypatch.setattr(drone_sdk, '_vehicle_family', 'copter')
    monkeypatch.setattr(drone_sdk, '_pilot_control', None)
    monkeypatch.setattr(drone_sdk, '_mav_send', lambda fn: fn(c))

    def cached(t, max_age=1.5):
        if t == 'HEARTBEAT':
            return SimpleNamespace(custom_mode=state['mode'], autopilot=PX4)
        return None
    monkeypatch.setattr(drone_sdk, '_fc_cached', cached)
    monkeypatch.setattr(drone_sdk, '_pump', lambda seconds=0.2: time.sleep(seconds))
    monkeypatch.setattr(drone_sdk, 'OFFBOARD_HZ', 50.0)
    assert drone_sdk.px4_velocity_ned(1.0, -2.0, 0.0, 0.1, hold_s=0.3)
    time.sleep(0.1)
    assert any(a[2] == 176 and a[5] == 6 for a in c.long), "asked for Offboard"
    state['mode'] = custom(6)                     # PX4 granted it
    time.sleep(0.4)
    assert drone_sdk._offboard_thread is None
    vel = [(a[8], a[9], a[10], a[15]) for a in c.local]
    assert vel[0] == (1.0, -2.0, 0.0, 0.1) and len(vel) >= 5
    assert vel[-1] == (0.0, 0.0, 0.0, 0.0), "stopped before leaving Offboard"
    assert c.long[-1][5:7] == (4, 3), "back in Hold"


# --------------------------------------------------------------------------- L5 actuator on PX4
def test_l5_actuator_flies_px4_in_hold_through_offboard():
    from ardupilot_l5 import ArduPilotActuator, estimator_confidence
    from vehicle_class import get_class
    sent = []

    class Px4Sdk:
        MAX_VELOCITY, MAX_ALTITUDE, MIN_ALTITUDE, MAX_YAW_RATE = 5.0, 20.0, 0.5, 45.0
        mode = custom(4, 3)

        def _fc_cached(self, t, max_age=1.5):
            return SimpleNamespace(autopilot=PX4, type=2, base_mode=128 | 1,
                                   custom_mode=self.mode, get_srcSystem=lambda: 1)

        def px4_velocity_body(self, *a):
            sent.append(a)
            return True

        def pilot_control(self):
            return None
    sdk = Px4Sdk()
    act = ArduPilotActuator('quadcopter', sdk=sdk, expected_sysid=1)
    assert act.send(np.array([1.0, 0.5, 0.2, 0.1]), get_class('quadcopter'), 0.1)
    assert sent[-1] == pytest.approx((1.0, -0.5, -0.2, -0.1))     # FLU+ENU -> FRD+NED
    sdk.mode = custom(4, 5)                                          # RTL: hands off
    assert not act.send(np.zeros(4), get_class('quadcopter'), 0.1)
    est = SimpleNamespace(flags=2 | 8 | 16, vel_ratio=0.2, pos_horiz_ratio=0.3)
    assert estimator_confidence(est) == 1.0
    est.flags |= 1024                                                # GPS glitch
    assert estimator_confidence(est) <= 0.3


# --------------------------------------------------------------------------- plane / VTOL on PX4
@pytest.fixture
def px4_link(monkeypatch):
    """drone_sdk connected to a PX4 vehicle that answers params and commands."""
    params = {'FW_LND_ANG': 5.0, 'COM_DISARM_PRFLT': 10.0, 'RTL_LAND_DELAY': 0.0,
              'FW_LAUN_DETCN_ON': 0.0, 'FW_LAUN_AC_THLD': 30.0}
    log = SimpleNamespace(params={}, commands=[], modes=[], missions=[])
    monkeypatch.setattr(drone_sdk, '_autopilot', PX4)
    monkeypatch.setattr(drone_sdk, '_connect', lambda: SimpleNamespace())
    monkeypatch.setattr(drone_sdk, '_get_param', lambda n, timeout=2.0: params.get(n))

    def set_param(n, v):
        log.params[n] = v
        return n in params or n.startswith('GF_') or n == 'NAV_LOITER_RAD'
    monkeypatch.setattr(drone_sdk, '_set_param', set_param)
    monkeypatch.setattr(drone_sdk, '_switch_mode', lambda m, timeout=8, **k: log.modes.append(m) or True)
    return log


def test_plane_geofence_on_px4_sets_gf_params_and_says_the_floor_is_not_enforced(px4_link, monkeypatch):
    import plane_sdk
    monkeypatch.setattr(plane_sdk, '_set_param', drone_sdk._set_param)
    assert plane_sdk.configure_safety_envelope(500, 120, 15) is False
    assert px4_link.params['GF_MAX_HOR_DIST'] == 500 and px4_link.params['GF_ACTION'] == 3
    assert 'FENCE_TYPE' not in px4_link.params
    assert plane_sdk.configure_safety_envelope(500, 120, 0) is True


def test_plane_launch_detection_on_px4(px4_link, monkeypatch):
    import plane_sdk
    monkeypatch.setattr(plane_sdk, '_set_param', drone_sdk._set_param)
    monkeypatch.setattr(plane_sdk, '_get_param', drone_sdk._get_param)
    assert plane_sdk.configure_launch_detection(min_accel_mss=20.0)
    assert px4_link.params == {'FW_LAUN_DETCN_ON': 1, 'FW_LAUN_AC_THLD': 20.0}


def test_plane_land_on_px4_uploads_a_shallow_approach_with_no_home_slot(px4_link, monkeypatch):
    import plane_sdk
    monkeypatch.setattr(plane_sdk, '_get_param', drone_sdk._get_param)
    monkeypatch.setattr(plane_sdk, '_upload_mission', lambda items: px4_link.missions.append(items) or True)
    monkeypatch.setattr(plane_sdk, '_set_current_mission_item', lambda seq=0: None)
    monkeypatch.setattr(plane_sdk, '_wait_for_disarm', lambda timeout=0: True)
    assert plane_sdk.land(37.0, -122.0, heading_deg=270.0, glide_start_alt_m=30.0)
    items = px4_link.missions[-1]
    assert [i['command'] for i in items] == [189, 16, 21]   # DO_LAND_START, WAYPOINT, NAV_LAND
    start, land = items[1], items[2]
    dist = drone_sdk._flat_dist_m(start['x'] / 1e7, start['y'] / 1e7, land['x'] / 1e7, land['y'] / 1e7)
    assert math.degrees(math.atan2(30.0, dist)) < 5.0
    assert start['y'] > land['y'], "landing heading west: the approach starts to the east"
    assert px4_link.modes[-1] == 'AUTO'


def test_plane_rtl_on_px4_keeps_it_circling_over_home(px4_link, monkeypatch):
    import plane_sdk
    monkeypatch.setattr(plane_sdk, '_set_param', drone_sdk._set_param)
    monkeypatch.setattr(plane_sdk, '_get_param', drone_sdk._get_param)
    assert plane_sdk.rtl(wait_for_loiter_s=0)
    assert px4_link.params['RTL_LAND_DELAY'] == -1 and px4_link.modes[-1] == 'RTL'


def test_vtol_transition_on_each_autopilot(px4_link, monkeypatch):
    import vtol_sdk
    sent = []
    monkeypatch.setattr(vtol_sdk, '_mav_command', lambda fn, cid, timeout=3: sent.append(cid) or (True, 0))
    states = iter(['mc', 'mc', 'fw'])
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: next(states, 'fw'))
    monkeypatch.setattr(vtol_sdk, '_altitude', lambda: 40.0)
    monkeypatch.setattr(vtol_sdk.time, 'sleep', lambda s: None)
    assert vtol_sdk.transition(True)
    assert sent == [3000] and px4_link.modes == []          # PX4: DO_VTOL_TRANSITION, no mode change
    monkeypatch.setattr(drone_sdk, '_autopilot', AP)
    states = iter(['fw', 'fw', 'mc'])
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: next(states, 'mc'))
    monkeypatch.setattr(drone_sdk, '_fc_heartbeat', heartbeat(AP, 20, 0))
    assert vtol_sdk.transition(False)
    assert px4_link.modes[-1] == 'QLOITER'                  # ArduPlane: by mode


def test_vtol_refuses_a_low_forward_transition(px4_link, monkeypatch):
    import vtol_sdk
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: 'mc')
    monkeypatch.setattr(vtol_sdk, '_altitude', lambda: 8.0)
    assert vtol_sdk.transition(True) is False


def test_vtol_lands_in_each_autopilots_vertical_landing_mode(px4_link, monkeypatch):
    import vtol_sdk
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: 'mc')
    monkeypatch.setattr(vtol_sdk, '_wait_for_disarm', lambda timeout=0: True)
    assert vtol_sdk.land()
    assert px4_link.modes[-1] == 'LAND'
    monkeypatch.setattr(drone_sdk, '_autopilot', AP)
    monkeypatch.setattr(drone_sdk, '_fc_heartbeat', heartbeat(AP, 20, 0))
    assert vtol_sdk.land()
    assert px4_link.modes[-1] == 'QLAND'


def test_backend_lands_a_vtol_without_an_approach_heading():
    from backends import HardwareBackend
    calls = []
    fake_vtol = SimpleNamespace(NEEDS_APPROACH_HEADING=False,
                                land=lambda lat, lon, heading: calls.append((lat, lon, heading)) or True)
    b = HardwareBackend(vehicle_class='vtol', plane_sdk=fake_vtol)
    assert b.land() is True and calls == [(None, None, None)]
    fake_plane = SimpleNamespace(get_wind_estimate=lambda: None, land=lambda *a: True)
    assert HardwareBackend(vehicle_class='fixedwing', plane_sdk=fake_plane).land() is False


class IntConn(RecConn):
    def __init__(self):
        super().__init__()
        self.ints, self.targets = [], []
        outer = self
        self.mav.command_int_send = lambda *a: outer.ints.append(a)
        self.mav.set_position_target_global_int_send = lambda *a: outer.targets.append(a)


@pytest.mark.parametrize("family", ["plane", "vtol"])
def test_ardupilot_plane_goto_is_a_reposition_not_a_position_target(monkeypatch, family):
    # ArduPlane GUIDED reads only the altitude of SET_POSITION_TARGET_GLOBAL_INT:
    # sent that, a plane told to fly somewhere stayed where it was (SITL).
    c = IntConn()
    monkeypatch.setattr(drone_sdk, '_autopilot', 3)
    monkeypatch.setattr(drone_sdk, '_vehicle_family', family)
    monkeypatch.setattr(drone_sdk, '_connect_locked', lambda: c)
    monkeypatch.setattr(drone_sdk, '_mav_send', lambda fn: fn(c))
    drone_sdk._send_position_target(-35.0, 149.0, 50.0)
    assert not c.targets
    (a,) = c.ints
    assert a[2] == px4.MAV_FRAME_GLOBAL_RELATIVE_ALT and a[3] == px4.MAV_CMD_DO_REPOSITION
    assert a[10:13] == (-350000000, 1490000000, 50.0)


def test_ardupilot_copter_goto_stays_a_position_target(monkeypatch):
    c = IntConn()
    monkeypatch.setattr(drone_sdk, '_autopilot', 3)
    monkeypatch.setattr(drone_sdk, '_vehicle_family', 'copter')
    monkeypatch.setattr(drone_sdk, '_connect_locked', lambda: c)
    monkeypatch.setattr(drone_sdk, '_mav_send', lambda fn: fn(c))
    drone_sdk._send_position_target(-35.0, 149.0, 50.0)
    assert c.targets and not c.ints


def test_ardupilot_plane_landing_mission_keeps_item_zero_for_home(monkeypatch):
    # With DO_LAND_START at item 0 ArduPilot overwrote it with home, AUTO began
    # at the NAV_LAND, and SITL touched down 110-230 m from the point.
    import plane_sdk
    sent = {}
    monkeypatch.setattr(plane_sdk, '_is_px4', lambda: False)
    monkeypatch.setattr(plane_sdk, 'get_position', lambda: (-35.36, 149.16, 40.0))
    monkeypatch.setattr(plane_sdk, '_upload_mission', lambda items: sent.setdefault('items', items) or True)
    monkeypatch.setattr(plane_sdk, '_set_current_mission_item', lambda seq: sent.setdefault('current', seq))
    monkeypatch.setattr(plane_sdk, '_set_mode', lambda mode, timeout=8: sent.setdefault('mode', mode))
    monkeypatch.setattr(plane_sdk, '_wait_for_disarm', lambda timeout: True)
    assert plane_sdk.land(-35.363, 149.165, heading_deg=0.0, glide_start_alt_m=30.0)
    cmds = [it['command'] for it in sent['items']]
    assert cmds == [16, 189, 16, 21]           # home slot, DO_LAND_START, approach, NAV_LAND
    assert sent['current'] == 1 and sent['mode'] == 'AUTO'
    approach, land = sent['items'][2], sent['items'][3]
    # Approach 250 m back along the reciprocal of the heading (south of a north landing).
    assert approach['x'] < land['x'] and approach['y'] == land['y']
    assert abs((land['x'] - approach['x']) / 1e7 * 111320.0 - 250.0) < 1.0
    assert approach['z'] == 30.0 and land['param4'] == 0.0


def test_ardupilot_vtol_goto_flies_wingborne_points_wingborne(monkeypatch):
    """Q_GUIDED_MODE left on after a hover leg made ArduPlane slow into a hover at
    every wingborne detour point; it is now on only while hovering."""
    import vtol_sdk
    params = {'Q_GUIDED_MODE': 0.0}
    sets = []

    def set_param(n, v):
        sets.append((n, v))
        params[n] = float(v)
        return True
    monkeypatch.setattr(vtol_sdk, '_Q_GUIDED', None)
    monkeypatch.setattr(vtol_sdk, '_get_param', lambda n, timeout=2.0: params.get(n))
    monkeypatch.setattr(vtol_sdk, '_set_param', set_param)
    monkeypatch.setattr(vtol_sdk, '_is_px4', lambda: False)
    monkeypatch.setattr(vtol_sdk, 'get_flight_mode', lambda: 'GUIDED')
    monkeypatch.setattr(vtol_sdk._sdk, '_send_position_target', lambda *a, **k: None)
    monkeypatch.setattr(vtol_sdk, '_INTENT', None)
    state = ['mc']
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: state[0])
    assert vtol_sdk.goto(37.0, -122.0, 30.0)
    assert params['Q_GUIDED_MODE'] == 1.0
    assert vtol_sdk.goto(37.0, -122.0, 30.0) and len(sets) == 1     # no needless re-set
    state[0] = 'fw'
    assert vtol_sdk.goto(37.0, -122.0, 50.0)
    assert params['Q_GUIDED_MODE'] == 0.0 and len(sets) == 2


def test_ardupilot_vtol_hover_leg_survives_a_transition_blip(monkeypatch):
    """Each new GUIDED point makes ArduPlane report a transition for a moment. The
    city run's hover leg read that blip as wingborne, switched Q_GUIDED_MODE off,
    and the aircraft went wingborne for good (67 km of circling). A transition
    coybot did not ask for is now read as the flight it did ask for."""
    import vtol_sdk
    params = {'Q_GUIDED_MODE': 1.0}
    monkeypatch.setattr(vtol_sdk, '_Q_GUIDED', None)
    monkeypatch.setattr(vtol_sdk, '_get_param', lambda n, timeout=2.0: params.get(n))
    monkeypatch.setattr(vtol_sdk, '_set_param', lambda n, v: params.__setitem__(n, float(v)) or True)
    monkeypatch.setattr(vtol_sdk, '_is_px4', lambda: False)
    monkeypatch.setattr(vtol_sdk, 'get_flight_mode', lambda: 'GUIDED')
    sent = []
    monkeypatch.setattr(vtol_sdk._sdk, '_send_position_target', lambda *a, **k: sent.append(a))
    state = ['to_fw']
    monkeypatch.setattr(vtol_sdk, 'vtol_state', lambda timeout=2.0: state[0])
    monkeypatch.setattr(vtol_sdk, '_INTENT', 'mc')          # took off, hovering
    assert vtol_sdk.is_hover_flight()
    assert vtol_sdk.goto(37.0, -122.0, 30.0)
    assert params['Q_GUIDED_MODE'] == 1.0                     # still flown as a hover
    # Gone wingborne to reach a far point: still a hover leg, so Q_GUIDED_MODE
    # stays on and ArduPlane hovers once there (off, it circled the point for good).
    state[0] = 'fw'
    assert vtol_sdk.goto(37.0, -122.0, 30.0)
    assert params['Q_GUIDED_MODE'] == 1.0
    state[0] = 'to_fw'
    # Asked to fly wingborne, the same transition is wingborne.
    monkeypatch.setattr(vtol_sdk, '_INTENT', 'fw')
    assert not vtol_sdk.is_hover_flight()
    assert vtol_sdk.goto(37.0, -122.0, 50.0)
    assert params['Q_GUIDED_MODE'] == 0.0
    # A settled state wins over the intent; no intent falls back to the direction.
    state[0] = 'mc'
    assert vtol_sdk.is_hover_flight()
    monkeypatch.setattr(vtol_sdk, '_INTENT', None)
    state[0] = 'to_mc'
    assert vtol_sdk.is_hover_flight()
    state[0] = 'to_fw'
    assert not vtol_sdk.is_hover_flight()


class _FakeQuadPlane:
    """Yaws at Q_YAW_RATE_MAX (90 deg/s) times the rudder stick, when it obeys."""

    def __init__(self, yaw=0.0, obeys=True, reversed_=False):
        self.yaw, self.obeys, self.rev = yaw, obeys, reversed_
        self.t, self.stick, self.overrides = 0.0, 0.0, []

    def override(self, ch, pwm, hold_s=1.0):
        self.overrides.append((ch, pwm))
        self.stick = 0.0 if pwm is None else (pwm - 1500.0) / 400.0 * (-1 if self.rev else 1)
        return True

    def sleep(self, dt):
        self.t += dt
        if self.obeys:
            self.yaw = (self.yaw + 90.0 * self.stick * dt) % 360.0


def _patch_quadplane(monkeypatch, fake, params):
    import vtol_sdk
    from types import SimpleNamespace
    monkeypatch.setattr(vtol_sdk, '_RUDDER', None)
    monkeypatch.setattr(vtol_sdk, '_Q_GUIDED', None)
    monkeypatch.setattr(vtol_sdk, '_set_param', lambda n, v: params.__setitem__(n, float(v)) or True)
    monkeypatch.setattr(vtol_sdk, '_is_px4', lambda: False)
    monkeypatch.setattr(vtol_sdk, '_get_param', lambda n, timeout=2.0: params.get(n))
    monkeypatch.setattr(vtol_sdk, 'get_attitude', lambda: (0.1, 0.1, fake.yaw))
    monkeypatch.setattr(vtol_sdk, 'time', SimpleNamespace(time=lambda: fake.t, sleep=fake.sleep))
    monkeypatch.setattr(vtol_sdk._sdk, '_fresh_position', lambda timeout=2.0: (37.0, -122.0, 30.0))
    monkeypatch.setattr(vtol_sdk._sdk, '_send_position_target', lambda *a, **k: None)
    monkeypatch.setattr(vtol_sdk._sdk, '_rc_override', fake.override)
    return vtol_sdk


ARDUPLANE_RC = {'Q_GUIDED_MODE': 0, 'STICK_MIXING': 1, 'RC_OPTIONS': 0, 'RCMAP_YAW': 4, 'RC4_TRIM': 1500,
                'RC4_MIN': 1100, 'RC4_MAX': 1900, 'RC4_DZ': 20, 'RC4_REVERSED': 0}


def test_arduplane_hovering_turns_by_the_rudder_stick(monkeypatch):
    """ArduPlane ignores a heading in a GUIDED hover target; it yaws only by the
    rudder stick. turn_to moves that stick, closed on the heading, then lets go."""
    fake = _FakeQuadPlane(yaw=10.0)
    vtol = _patch_quadplane(monkeypatch, fake, ARDUPLANE_RC)
    assert vtol.turn_to(260.0)                         # 110 deg to the left
    assert abs((fake.yaw - 260.0 + 180) % 360 - 180) <= 5.0
    assert fake.overrides[0][0] == 4 and fake.overrides[0][1] < 1500     # left rudder
    assert fake.overrides[-1] == (4, None)                               # handed back
    assert vtol._Q_GUIDED == 1     # held as a hover, not a GUIDED point flown wingborne


def test_arduplane_reversed_rudder_still_turns_the_right_way(monkeypatch):
    fake = _FakeQuadPlane(yaw=0.0, reversed_=True)
    vtol = _patch_quadplane(monkeypatch, fake, {**ARDUPLANE_RC, 'RC4_REVERSED': 1})
    assert vtol.turn_to(90.0) and abs(fake.yaw - 90.0) <= 5.0


def test_arduplane_turn_gives_up_when_it_cannot(monkeypatch):
    fake = _FakeQuadPlane(yaw=0.0, obeys=False)        # override ignored (wrong GCS id)
    vtol = _patch_quadplane(monkeypatch, fake, ARDUPLANE_RC)
    assert vtol.turn_to(90.0) is False and fake.overrides[-1] == (4, None) and fake.t < 5.0
    fake2 = _FakeQuadPlane()
    vtol = _patch_quadplane(monkeypatch, fake2, {**ARDUPLANE_RC, 'STICK_MIXING': 0})
    assert vtol.turn_to(90.0) is False and fake2.overrides == []


def test_ardupilot_vtol_hover_reach_is_half_the_loiter_radius(monkeypatch):
    import vtol_sdk
    monkeypatch.setattr(vtol_sdk, '_HOVER_REACH', None)
    monkeypatch.setattr(vtol_sdk, '_is_px4', lambda: False)
    monkeypatch.setattr(vtol_sdk, '_get_param', lambda n, timeout=2.0: {'WP_LOITER_RAD': -80.0}.get(n))
    assert vtol_sdk.hover_reach_m() == 40.0
    monkeypatch.setattr(vtol_sdk, '_HOVER_REACH', None)
    monkeypatch.setattr(vtol_sdk, '_is_px4', lambda: True)
    assert vtol_sdk.hover_reach_m() is None
