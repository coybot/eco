"""
VTOL SDK - takeoff, transition, wingborne flight and vertical landing for a VTOL
(ArduPlane QuadPlane / tiltrotor / tailsitter, or a PX4 VTOL), via pymavlink.

A VTOL is two aircraft in one: it takes off and lands like a multicopter (MC,
"hover") and cruises like a fixed-wing (FW). This module flies both halves on
both autopilots, built on drone_sdk (link, telemetry, modes) and plane_sdk
(wingborne primitives). It exposes plane_sdk's interface (goto, orbit, rtl, land,
get_wind_estimate, configure_safety_envelope...) so HardwareBackend drives it in
place of plane_sdk, with vertical takeoff and landing instead of a hand launch and
a glide approach.

Where the autopilots differ:

    takeoff      ArduPlane: GUIDED + MAV_CMD_NAV_TAKEOFF (a QuadPlane "user
                 takeoff", vertical). PX4: Hold + MAV_CMD_NAV_TAKEOFF, which a
                 PX4 VTOL in hover flies as a vertical takeoff and ends in Hold.
    transition   ArduPlane takes MAV_CMD_DO_VTOL_TRANSITION only in AUTO, so it
                 changes state by mode: a fixed-wing mode (LOITER) to go
                 wingborne, a Q mode (QLOITER) to hover. PX4 takes
                 MAV_CMD_DO_VTOL_TRANSITION in any mode and keeps its mode.
    hover goto   PX4: DO_REPOSITION in hover hovers at the point. ArduPlane:
                 GUIDED with Q_GUIDED_MODE=1 flies to the point and hovers there.
    land         Back to hover first (both), then ArduPlane QLAND / PX4
                 AUTO.LAND, which in hover descends vertically where it is.

The state (hover / wingborne / transitioning) is read from EXTENDED_SYS_STATE's
vtol_state, which both autopilots send.

STATUS: flown in SITL only (ArduPlane quadplane, PX4 SIH standard_vtol). Not
flown on hardware. Units: metres, m/s, degrees; altitudes relative to home.
"""

import math
import time

from pymavlink import mavutil

import drone_sdk as _sdk
import plane_sdk as _plane
from drone_sdk import (  # noqa: F401 - re-exported for callers of this module
    _connect, _mav_send, _mav_recv, _mav_command, _mavlink_lock, _log, _clamp,
    _set_param, _get_param, _drain_statustext, _wait_for_mode, _wait_for_disarm,
    _check_preflight_status, disconnect, is_armed, get_position, get_attitude,
    get_battery, get_telemetry, get_flight_mode, autopilot_name,
)
from plane_sdk import wait_for_orbit_laps, get_wind_estimate  # noqa: F401
try:
    import px4_compat as _px4
except ImportError:  # pragma: no cover
    from . import px4_compat as _px4

# =============================================================================
# Limits. A VTOL hovers, so its floor is a hover floor, not a stall-margin floor;
# going wingborne needs room below for the transition's sink.
# =============================================================================
MIN_ALTITUDE = 2.0             # m above home: lowest hover target
MAX_ALTITUDE = 120.0           # m above home
TRANSITION_MIN_ALT_M = 20.0    # m: no forward transition below this
MIN_LOITER_RADIUS = _plane.MIN_LOITER_RADIUS
DEFAULT_LOITER_RADIUS = _plane.DEFAULT_LOITER_RADIUS
MIN_AIRSPEED = _plane.MIN_AIRSPEED
MAX_AIRSPEED = _plane.MAX_AIRSPEED

# HardwareBackend: lands vertically, so it needs no into-wind approach heading.
NEEDS_APPROACH_HEADING = False
VERTICAL_TAKEOFF = True

MSG_EXTENDED_SYS_STATE = 245
_STATES = {1: 'to_fw', 2: 'to_mc', 3: 'mc', 4: 'fw'}   # MAV_VTOL_STATE


def _is_px4():
    with _mavlink_lock:
        _connect()
    return _sdk._is_px4()


def _request_state_stream(hz=2.0):
    _mav_send(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        MSG_EXTENDED_SYS_STATE, int(1e6 / hz), 0, 0, 0, 0, 0))


def vtol_state(timeout=2.0):
    """'mc' (hovering), 'fw' (wingborne), 'to_fw' / 'to_mc' (transitioning), or
    None if the autopilot does not say (not a VTOL, or no EXTENDED_SYS_STATE)."""
    msg = _sdk._fc_cached('EXTENDED_SYS_STATE', max_age=1.5)
    if msg is None:
        _request_state_stream()
        msg = _mav_recv('EXTENDED_SYS_STATE', timeout=timeout)
    if msg is None:
        return None
    return _STATES.get(int(msg.vtol_state))


def is_hovering():
    return vtol_state() == 'mc'


_INTENT = None     # 'mc' / 'fw': the flight coybot last asked for (takeoff, transition)


def _set_intent(state):
    global _INTENT
    _INTENT = state


def is_hover_flight():
    """True when the aircraft is flying as a multicopter: hovering, or in a
    transition coybot did not ask for. Each new GUIDED point makes ArduPlane report
    a transition to wingborne for a moment, until its VTOL loiter takes over again;
    read raw, that blip turned a hover leg into wingborne flight for good (goto
    switched Q_GUIDED_MODE off, and the aircraft circled the city for 42 min).
    A transition is read as the flight coybot last asked for."""
    state = vtol_state()
    if state in ('mc', 'fw'):
        return state == 'mc'
    if _INTENT is not None:
        return _INTENT == 'mc'
    return state == 'to_mc'


def is_wingborne():
    return vtol_state() == 'fw'


def _altitude():
    pos = _sdk._fresh_position(timeout=2.0) if hasattr(_sdk, '_fresh_position') else None
    if pos is None:
        _, _, alt = get_position()
        return alt
    return pos[2]


def _amsl_now(timeout=1.0):
    msg = _mav_recv('GLOBAL_POSITION_INT', timeout=timeout)
    return msg.alt / 1000.0 if msg else None


# =============================================================================
# Takeoff
# =============================================================================

def takeoff(altitude_m, timeout_s=60):
    """Take off vertically and hover at altitude_m above home. True once there.

    ArduPlane: GUIDED, arm, MAV_CMD_NAV_TAKEOFF (relative altitude), a QuadPlane
    user takeoff. PX4: Hold, arm, MAV_CMD_NAV_TAKEOFF (AMSL altitude), flown as a
    vertical takeoff that ends hovering in Hold."""
    altitude_m = _clamp(altitude_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    _request_state_stream()
    ok, issues = _check_preflight_status()
    if not ok:
        for issue in issues:
            _log(f"  WARNING: {issue}")
    if not _plane._set_mode('GUIDED'):
        _log("ERROR: could not enter GUIDED / Hold for takeoff")
        return False
    start_amsl = _amsl_now(timeout=2.0)
    if not is_armed():
        ack_ok, result = _mav_command(
            lambda m: m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0), 400)
        if not ack_ok:
            _log(f"Arm failed! (result={result})")
            _drain_statustext()
            return False
        # The ACK comes before the next HEARTBEAT, and is_armed() takes one up
        # to 1.5 s old: wait to see the armed one, or the climb loop below
        # reads the pre-arm heartbeat as "disarmed during takeoff".
        armed_by = time.time() + 3.0
        while time.time() < armed_by and not is_armed():
            time.sleep(0.2)
    nan = float('nan')
    if _is_px4():
        target_amsl = _sdk._px4_amsl(0.0) + altitude_m
        params = (0, 0, 0, nan, nan, nan, float(target_amsl))
    else:
        params = (0, 0, 0, 0, 0, 0, float(altitude_m))
    ack_ok, result = _mav_command(
        lambda m: m.mav.command_long_send(
            m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            *params), 22)
    if not ack_ok:
        _log(f"ERROR: takeoff refused (result={result})")
        _drain_statustext()
        if start_amsl is not None:
            _sdk._disarm_if_on_ground(start_amsl)
        return False
    _log(f"Vertical takeoff to {altitude_m:g} m...")
    home_amsl = _sdk._px4_amsl(0.0) if _is_px4() else None
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg is None:
            continue
        # PX4 moves its home altitude in flight: judge the climb in AMSL.
        up = (msg.alt / 1000.0 - home_amsl) if home_amsl is not None else msg.relative_alt / 1000.0
        if up >= altitude_m * 0.95 - 0.3:
            _set_intent('mc')
            _log(f"Hovering at {up:.1f} m")
            return True
        if not is_armed():
            _log("ERROR: disarmed during takeoff")
            return False
    _log("WARNING: takeoff climb timed out")
    return False


# HardwareBackend and other plane_sdk callers ask a fixed-wing to hand_launch():
# a VTOL answers by taking off vertically.
def hand_launch(altitude_m, **_ignored):
    return takeoff(altitude_m)


def configure_launch_detection(*_args, **_kwargs):
    """Nothing to configure: a VTOL takes off vertically, no throw to detect."""
    return True


# =============================================================================
# Transitions
# =============================================================================

def transition(to_fixed_wing, timeout_s=40):
    """Change between hovering and wingborne flight. True once the autopilot
    reports the new state. Refuses a forward transition below TRANSITION_MIN_ALT_M."""
    want = 'fw' if to_fixed_wing else 'mc'
    state = vtol_state()
    if state == want:
        _set_intent(want)
        return True
    if to_fixed_wing:
        alt = _altitude()
        if alt is None or alt < TRANSITION_MIN_ALT_M:
            _log(f"TRANSITION REFUSED: {alt if alt is not None else '?'} m is below the "
                 f"{TRANSITION_MIN_ALT_M:g} m a forward transition needs")
            return False
    _set_intent(want)
    if _is_px4():
        ack_ok, result = _mav_command(
            lambda m: _px4.send_vtol_transition(m, to_fixed_wing), _px4.MAV_CMD_DO_VTOL_TRANSITION)
        if not ack_ok:
            _log(f"PX4 refused the VTOL transition (result={result})")
            _drain_statustext()
            return False
    else:
        # ArduPlane: DO_VTOL_TRANSITION only in AUTO, so change by mode.
        mode = 'LOITER' if to_fixed_wing else 'QLOITER'
        if not _plane._set_mode(mode):
            return False
    _log(f"Transitioning to {'wingborne' if to_fixed_wing else 'hover'} flight...")
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if vtol_state() == want:
            _log(f"Now {'wingborne' if to_fixed_wing else 'hovering'}")
            return True
        time.sleep(0.5)
    _log(f"WARNING: transition not complete after {timeout_s} s (state {vtol_state()})")
    return False


def transition_to_fixed_wing(timeout_s=40):
    return transition(True, timeout_s)


def transition_to_hover(timeout_s=40):
    return transition(False, timeout_s)


# =============================================================================
# Flying
# =============================================================================

_Q_GUIDED = None   # ArduPlane Q_GUIDED_MODE as last read or set here


def _set_q_guided(on):
    """ArduPlane Q_GUIDED_MODE: on, a GUIDED point is flown as a VTOL approach
    (fly there, then hover); off, it is flown wingborne and circled. Left on after
    a hover leg, every detour point of a wingborne flight slowed it back into a
    hover. Read once, then set only when it must change."""
    global _Q_GUIDED
    if _Q_GUIDED is None:
        _Q_GUIDED = _get_param('Q_GUIDED_MODE')
    if _Q_GUIDED is not None and (_Q_GUIDED >= 1) == bool(on):
        return True
    ok = _set_param('Q_GUIDED_MODE', 1 if on else 0)
    _Q_GUIDED = (1 if on else 0) if ok else None
    return ok


def goto(lat, lon, alt, max_alt=MAX_ALTITUDE, hover=None, yaw_deg=None):
    """Fly to a point (altitude above home). hover=None keeps the current state:
    hovering, it moves as a multicopter and hovers there; wingborne, it flies
    there and circles. hover=True/False transitions first."""
    alt = _clamp(alt, MIN_ALTITUDE, max_alt, "altitude")
    if hover is not None and not transition(not hover):
        return False
    hovering = is_hover_flight()
    if _is_px4():
        # DO_REPOSITION: hovers at the point, or circles it when wingborne.
        _sdk._send_position_target(lat, lon, alt, yaw_deg if hovering else None)
        return True
    # ArduPlane flies a GUIDED point as a fixed-wing unless Q_GUIDED_MODE is on,
    # and as a fly-there-then-hover approach when it is.
    # Q_GUIDED_MODE follows the flight asked for, not the one measured: a hover
    # leg's point beyond the loiter radius is flown on the wing then hovered over,
    # and switching it off then (wingborne, measured) left the aircraft circling
    # the point for good.
    hover_leg = (_INTENT == 'mc') if _INTENT is not None else hovering
    if not _set_q_guided(hover_leg):
        _log("WARNING: Q_GUIDED_MODE not set: ArduPlane may fly this point "
             + ("wingborne" if hover_leg else "as a VTOL approach"))
    if get_flight_mode() != 'GUIDED' and not _plane._set_mode('GUIDED'):
        return False
    _sdk._send_position_target(lat, lon, alt, yaw_deg if hovering else None)
    return True


_HOVER_REACH = None


def hover_reach_m():
    """How far off a GUIDED point may be and still be flown as a hover; None for
    no limit (PX4). ArduPlane flies a point beyond its loiter radius (WP_LOITER_RAD)
    on the wing, Q_GUIDED_MODE or not, and hovers only once there: a hover leg
    sent 400 m ahead crossed the city wingborne. Half the radius, read once."""
    global _HOVER_REACH
    if _is_px4():
        return None
    if _HOVER_REACH is None:
        r = _get_param('WP_LOITER_RAD')
        _HOVER_REACH = max(10.0, 0.5 * abs(float(r))) if r else 30.0
    return _HOVER_REACH


_RUDDER = None     # ArduPlane: (channel, trim, min, max, deadzone, reversed), or a reason it cannot


def _rudder():
    """The rudder (yaw) stick as ArduPlane maps it, read once: None plus a reason
    when coybot cannot turn the aircraft with it."""
    global _RUDDER
    if _RUDDER is not None:
        return _RUDDER
    if not (_get_param('STICK_MIXING') or 0):
        return None, "STICK_MIXING is 0: ArduPlane ignores the rudder stick in GUIDED"
    if int(_get_param('RC_OPTIONS') or 0) & 2:
        return None, "RC_OPTIONS ignores MAVLink RC overrides"
    ch = int(_get_param('RCMAP_YAW') or 4)
    g = lambda k, d: _get_param(f'RC{ch}_{k}') or d
    _RUDDER = ((ch, g('TRIM', 1500), g('MIN', 1100), g('MAX', 1900), g('DZ', 0),
                bool(_get_param(f'RC{ch}_REVERSED') or 0)), "")
    return _RUDDER


def turn_to(heading_deg, tol_deg=5.0, timeout_s=12.0):
    """Turn on the spot to a compass heading while hovering, and hold position.

    PX4 takes the heading with the position target. ArduPlane hovering in GUIDED
    has no heading input from a ground station: its VTOL controller yaws only by
    the pilot's rudder stick (with STICK_MIXING on) and weathervaning, so a
    heading in the position target is ignored. coybot moves the rudder stick by
    an RC override, closed on the measured heading, then hands it back.
    Returns True once within tol_deg; False if it cannot or did not turn."""
    pos = _sdk._fresh_position(timeout=2.0)
    if pos is None:
        return False
    if _is_px4():
        _sdk._send_position_target(pos[0], pos[1], max(pos[2], MIN_ALTITUDE), heading_deg)
        return True
    rud, why = _rudder()
    if rud is None:
        _log(f"turn_to: cannot turn the aircraft on the spot ({why})")
        return False
    ch, trim, lo, hi, dz, rev = rud
    # Hold here as a hover. With Q_GUIDED_MODE still off (no hover move yet) a
    # GUIDED point starts a transition to wingborne flight, and mid-transition
    # the rudder does not turn it on the spot (the first city leg failed so).
    if not _set_q_guided(True):
        _log("turn_to: Q_GUIDED_MODE not set: holding here may start a transition")
    _sdk._send_position_target(pos[0], pos[1], max(pos[2], MIN_ALTITUDE))
    t0 = time.time()
    first = None
    ok = False
    try:
        while time.time() - t0 < timeout_s:
            att = get_attitude()
            if att == (0, 0, 0):
                continue
            yaw = att[2] % 360.0
            first = yaw if first is None else first
            err = (heading_deg - yaw + 180.0) % 360.0 - 180.0
            if abs(err) <= tol_deg:
                ok = True
                break
            if time.time() - t0 > 3.0 and abs((yaw - first + 180.0) % 360.0 - 180.0) < 3.0:
                _log("turn_to: the rudder override had no effect (check MAV_GCS_SYSID / "
                     "SYSID_MYGCS matches coybot's MAVLink id 255)")
                break
            # Stick: proportional, at least clear of the deadzone; right rudder yaws right.
            frac = max(-1.0, min(1.0, err / 60.0))
            frac = math.copysign(max(abs(frac), 0.15), frac)
            if rev:
                frac = -frac
            span = (hi - trim) if frac > 0 else (trim - lo)
            pwm = trim + math.copysign(dz, frac) + frac * max(0.0, span - dz)
            _sdk._rc_override(ch, pwm, hold_s=1.0)
            time.sleep(0.1)
    finally:
        _sdk._rc_override(ch, None, hold_s=1.0)            # hand the stick back
    return ok


def orbit(lat, lon, radius_m=DEFAULT_LOITER_RADIUS, alt_m=None, clockwise=True):
    """Circle a point wingborne (transitions first if hovering and high enough)."""
    if not transition(True):
        return False
    return _plane.orbit(lat, lon, radius_m=radius_m, alt_m=alt_m, clockwise=clockwise)


def hold():
    """Stop and stay: hover in place if hovering, circle here if wingborne."""
    if is_hover_flight():
        if _is_px4():
            pos = _sdk._fresh_position(timeout=2.0)
            if pos is None:
                return False
            _sdk._send_position_target(pos[0], pos[1], max(pos[2], MIN_ALTITUDE))
            return True
        return _plane._set_mode('QLOITER')
    lat, lon, alt = get_position()
    return _plane.orbit(lat, lon, alt_m=alt)


def rtl(wait_for_loiter_s=10):
    """Return to launch and circle over home wingborne (as plane_sdk.rtl: coming
    back and landing are separate; land() lands vertically)."""
    _set_intent(None)          # the autopilot decides how it flies home
    return _plane.rtl(wait_for_loiter_s=wait_for_loiter_s)


def land(approach_lat=None, approach_lon=None, heading_deg=None, alt_m=0.0,
         disarm_timeout_s=240, **_ignored):
    """Land vertically, on the point if one is given. heading_deg is accepted for
    plane_sdk's interface and not needed: a VTOL lands into no particular wind.

    ArduPlane: GUIDED to the point with Q_GUIDED_MODE on, which flies its own
    VTOL approach (airbrake, transition, position1/2) and ends hovering over it;
    then QLAND. It cannot creep far in hover: sent a point 100 m away while
    hovering, it transitions to fly there anyway.
    PX4: DO_REPOSITION to the point (circling it if wingborne), back to hover,
    hover back over the point the transition overshot, then AUTO.LAND, which in
    hover comes straight down."""
    point = approach_lat is not None and approach_lon is not None
    if point and not _is_px4():
        if not _ardupilot_vtol_approach(approach_lat, approach_lon):
            return False
    else:
        if point:
            _fly_over(approach_lat, approach_lon,
                      lambda: 5.0 if is_hover_flight() else DEFAULT_LOITER_RADIUS * 1.5, 300, 15.0)
        if vtol_state() not in (None, 'mc') and not transition(False):
            _log("ERROR: could not return to hover for a vertical landing")
            return False
        if point:
            # The transition ends wherever the slow-down left it, ~80 m off in SITL.
            _fly_over(approach_lat, approach_lon, lambda: 3.0, 120, 3.0)
    mode = 'LAND' if _is_px4() else 'QLAND'
    if not _plane._set_mode(mode):
        return False
    _log("Vertical landing - waiting for touchdown/disarm...")
    return _wait_for_disarm(timeout=disarm_timeout_s)


def _distance_to(lat, lon):
    here = get_position()
    return _sdk._flat_dist_m(here[0], here[1], lat, lon) if here else None


def _fly_over(lat, lon, radius_fn, timeout_s, skip_within_m):
    """goto() the point at the current height and wait to be within radius_fn()
    of it. True once there; False (with a warning) at the timeout."""
    d = _distance_to(lat, lon)
    if d is not None and d <= skip_within_m:
        return True
    alt = max(_altitude() or TRANSITION_MIN_ALT_M, MIN_ALTITUDE)
    if not goto(lat, lon, alt):
        _log("WARNING: could not send the landing point")
        return False
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        d = _distance_to(lat, lon)
        if d is not None and d <= radius_fn():
            return True
        time.sleep(1.0)
    _log(f"WARNING: still {d if d is not None else float('nan'):.0f} m from the landing point "
         f"after {timeout_s:g} s; landing here")
    return False


def _ardupilot_vtol_approach(lat, lon, timeout_s=300):
    """ArduPlane: GUIDED to the point with Q_GUIDED_MODE=1, and wait until it
    hovers within 5 m of it. A timeout lands where it is (warned), as PX4's does."""
    _set_intent('mc')
    if not _set_q_guided(True):
        _log("WARNING: Q_GUIDED_MODE not set: ArduPlane may circle the point instead")
    if get_flight_mode() != 'GUIDED' and not _plane._set_mode('GUIDED'):
        return False
    alt = max(_altitude() or TRANSITION_MIN_ALT_M, MIN_ALTITUDE)
    _sdk._send_position_target(lat, lon, alt)
    _log("VTOL approach to the landing point...")
    t0 = time.time()
    d = None
    while time.time() - t0 < timeout_s:
        d = _distance_to(lat, lon)
        if d is not None and d <= 5.0 and is_hovering():
            return True
        time.sleep(1.0)
    _log(f"WARNING: approach not finished after {timeout_s} s "
         f"({d if d is not None else float('nan'):.0f} m off); landing here")
    return True


def configure_safety_envelope(fence_radius_m, fence_max_alt_m, min_alt_floor_m=None,
                              action='RTL'):
    """Geofence: a circle round home and a ceiling, on either autopilot. No
    minimum-altitude floor: a VTOL descends through any floor to land vertically,
    and ArduPilot's floor fence would trip the landing. Returns True when the
    circle and ceiling are set."""
    if min_alt_floor_m:
        _log(f"VTOL: no minimum-altitude fence ({min_alt_floor_m:g} m asked): it would trip "
             "the vertical landing")
    if _is_px4():
        return _plane._px4_safety_envelope(fence_radius_m, fence_max_alt_m, None, action)
    action_map = {'REPORT': 0, 'RTL': 1, 'RTL_OR_LAND': 4}
    ok = True
    ok &= _set_param('FENCE_AUTOENABLE', 3)        # ONLY_WHEN_ARMED
    ok &= _set_param('FENCE_TYPE', 1 | 2)          # max altitude | circle
    ok &= _set_param('FENCE_RADIUS', fence_radius_m)
    ok &= _set_param('FENCE_ALT_MAX', fence_max_alt_m)
    ok &= _set_param('FENCE_ACTION', action_map.get(action, 1))
    if not ok:
        _log("WARNING: one or more geofence parameters not ACKed")
    return ok
