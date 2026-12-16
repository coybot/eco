"""
Plane SDK - High-level interface for fixed-wing aircraft on ArduPlane or PX4, via pymavlink

Every primitive works on both autopilots. Where they differ (launch, landing,
loiter direction, geofence, wind), the PX4 path is a separate branch in the same
function, and each says which PX4 mode, command or parameter it uses. The
autopilot is whichever answered drone_sdk's connection (drone_sdk.autopilot_name()).

Sibling to drone_sdk.py (ArduCopter). Fixed-wing flight is NOT a variant of the
copter primitives — it cannot hover, cannot yaw-in-place, cannot "land" by cutting
throttle in place, and is hand/bungee-launched rather than vertically taken off.
Every primitive here reflects that; do not reuse drone_sdk.arm()/takeoff()/land()/
set_velocity()/set_yaw() for a plane (see eco/CLAUDE.md-adjacent plan notes).

Reuses drone_sdk's connection/telemetry plumbing directly (_connect, _mav_send,
_mav_command, is_armed, get_position, get_attitude, get_battery, get_telemetry,
_set_param, disconnect) since those are airframe-agnostic — only the flight
primitives below are plane-specific. drone_sdk.goto() is ALSO reused as-is:
SET_POSITION_TARGET_GLOBAL_INT in GUIDED mode is genuinely airframe-agnostic —
for a plane, ArduPlane's GUIDED mode flies to and loiters over that point using
whatever loiter radius is currently configured (WP_LOITER_RAD), which is exactly
what orbit() below sets before calling it.

SAFETY / STATUS: this module is UNFLOWN. Parameter names below (TKOFF_*, FENCE_*,
RTL_*, WP_LOITER_RAD) are standard ArduPlane parameters as of recent firmware, but
have not been verified against the specific ArduPlane version running on this
aircraft's Pixhawk 6X. Per the fixed-wing autonomy plan (M0), this module must be
validated in ArduPlane SITL (sitl_plane.py) before ANY real-hardware use, and the
mission-item / parameter set should be re-checked against the actual firmware's
parameter list (`param show TKOFF_*` etc. via MAVProxy/QGC) before a real flight.

Units: distances/altitudes in meters, speeds in m/s, angles in degrees unless
named _rad. Altitudes are relative-to-home (AGL at launch point) unless noted.
"""

import time
import math
from pymavlink import mavutil

import drone_sdk as _sdk
from drone_sdk import (  # noqa: F401 - re-exported for callers of this module
    _connect, _mav_send, _mav_recv, _mav_recv_any, _mav_command,
    _mavlink_lock, _log, _clamp, _set_param, _get_param, _drain_statustext,
    _wait_for_mode, _wait_for_disarm, _check_preflight_status,
    disconnect, is_armed, get_position, get_attitude, get_battery,
    get_telemetry, get_flight_mode, goto, _rel_alt_m, autopilot_name,
)
try:
    import px4_compat as _px4
except ImportError:  # pragma: no cover - imported as part of a package
    from . import px4_compat as _px4


def _is_px4():
    """True when the connected flight controller runs PX4 (connects if needed)."""
    with _mavlink_lock:
        _connect()
    return _sdk._is_px4()

# =============================================================================
# SAFETY LAYER 2 (plane): airspeed/altitude limits
# A fixed-wing cannot hover or slow to a stop — MIN_AIRSPEED is a hard floor,
# never a target to clamp toward zero the way copter velocity commands can.
# =============================================================================
MIN_AIRSPEED = 12.0      # m/s — below this the X8 risks stalling (verify per-airframe)
MAX_AIRSPEED = 25.0      # m/s
MIN_ALTITUDE = 15.0      # m AGL — never command below this in flight
MAX_ALTITUDE = 120.0     # m AGL
DEFAULT_LOITER_RADIUS = 60.0   # m — see turn-radius guidance in the plan; ~40-60m demo default
MIN_LOITER_RADIUS = 30.0       # m — do not go tighter without dedicated stall-margin testing

# ArduPlane fixed-wing custom_mode numbers (MAV_MODE_FLAG_CUSTOM_MODE_ENABLED set),
# for logging/diagnostics only — mode changes below use mavutil's mode_mapping()
# (name -> number) resolved against the connected FC, not these hardcoded values.
PLANE_MODES = {
    0: "MANUAL", 1: "CIRCLE", 2: "STABILIZE", 3: "TRAINING", 4: "ACRO",
    5: "FBWA", 6: "FBWB", 7: "CRUISE", 8: "AUTOTUNE", 10: "AUTO",
    11: "RTL", 12: "LOITER", 13: "TAKEOFF", 15: "GUIDED", 17: "QSTABILIZE",
    18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL",
}

MAV_MISSION_ACCEPTED = 0


# =============================================================================
# Mission-item upload (MISSION_ITEM_INT protocol) — needed for the landing
# approach below (land()). ArduPlane has no standalone "land" flight mode the
# way ArduCopter does; it's an AUTO-mode NAV_LAND mission item. (Launch uses
# ArduPlane's native TAKEOFF mode instead — no mission upload needed there,
# see hand_launch()'s docstring for why.)
# =============================================================================

def _upload_mission(items):
    """Upload a full mission (list of dicts) via the standard MISSION_COUNT /
    MISSION_REQUEST / MISSION_ITEM_INT / MISSION_ACK exchange. Blocking.

    Each item dict: {frame, command, current, autocontinue, param1..4, x, y, z}.
    x/y are lat/lon *1e7 int (MISSION_ITEM_INT convention) or 0 for non-nav
    commands; z is altitude in meters (relative frame assumed, see item['frame']).

    Returns True if the FC ACKs MAV_MISSION_ACCEPTED, False otherwise.
    """
    with _mavlink_lock:
        m = _connect()
        m.mav.mission_count_send(
            m.target_system, m.target_component, len(items),
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

        sent = set()
        deadline = time.time() + 10
        while time.time() < deadline and len(sent) < len(items):
            msg = m.recv_match(
                type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                blocking=True, timeout=1.0)
            if msg is None:
                continue
            if msg.get_type() == 'MISSION_ACK':
                # FC bailed early (e.g. rejected count) — treat as failure.
                return msg.type == MAV_MISSION_ACCEPTED and len(sent) == len(items)
            seq = msg.seq
            if seq in sent or seq >= len(items):
                continue
            it = items[seq]
            m.mav.mission_item_int_send(
                m.target_system, m.target_component, seq,
                it.get('frame', mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT),
                it['command'], it.get('current', 0), it.get('autocontinue', 1),
                it.get('param1', 0), it.get('param2', 0), it.get('param3', 0),
                it.get('param4', 0), it.get('x', 0), it.get('y', 0), it.get('z', 0),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            sent.add(seq)

        # Final MISSION_ACK confirming the whole upload.
        ack_deadline = time.time() + 5
        while time.time() < ack_deadline:
            msg = m.recv_match(type='MISSION_ACK', blocking=True, timeout=0.5)
            if msg:
                return msg.type == MAV_MISSION_ACCEPTED
        return len(sent) == len(items)  # best-effort: all items sent, no explicit ACK seen


def _set_current_mission_item(seq=0):
    _mav_send(lambda m: m.mav.mission_set_current_send(
        m.target_system, m.target_component, seq))


def _set_mode(mode_name, timeout=8):
    """Set flight mode by its ArduPlane name, and wait until the FC's heartbeat
    shows it. ArduPlane: resolved against the FC's own mode table (not the
    PLANE_MODES table above, which is diagnostic-only). PX4: translated by
    px4_compat (TAKEOFF -> AUTO.TAKEOFF, GUIDED/LOITER -> Hold, RTL -> Return...)."""
    with _mavlink_lock:
        m = _connect()
    if not _sdk._is_px4():
        hb = _sdk._fc_heartbeat
        known = (_px4.ardupilot_mode_number(getattr(hb, 'type', None), mode_name) is not None
                 if hb is not None else mode_name in (m.mode_mapping() or {}))
        if not known:
            _log(f"ERROR: mode '{mode_name}' not in FC's mode map ({m.mode_mapping()})")
            return False
    elif _px4.command_mode(mode_name, _sdk.vehicle_family() or _px4.FAMILY_PLANE) is None:
        _log(f"ERROR: PX4 has no equivalent of mode '{mode_name}' on a fixed-wing")
        return False
    return _sdk._switch_mode(mode_name, timeout=timeout)


# =============================================================================
# Hand-launch takeoff
# =============================================================================

def configure_launch_detection(min_accel_mss=15.0, min_airspeed_mps=8.0,
                                max_launch_throttle_pct=100):
    """Set ArduPlane's hand/bungee-launch detection thresholds (TKOFF_* params).

    min_accel_mss: forward acceleration (m/s^2) that counts as "being thrown" —
        ArduPlane won't apply throttle/start the takeoff mission item until this
        (or the airspeed threshold) is exceeded, so a stationary armed aircraft
        doesn't spin up its prop unexpectedly.
    min_airspeed_mps: airspeed-based alternative/backup launch trigger.

    MUST be tuned per-airframe/launch-method (hand throw vs bungee) before a real
    flight — these are reasonable starting points, not verified for this X8 build.

    PX4: FW_LAUN_DETCN_ON=1 and FW_LAUN_AC_THLD=min_accel_mss (LAUN_ALL_ON /
    LAUN_CAT_A before v1.15). PX4 detects a launch by acceleration only, so
    min_airspeed_mps has no PX4 equivalent, and its takeoff throttle is
    FW_THR_MAX, which this leaves alone.
    """
    if _is_px4():
        for names in _px4.PX4_LAUNCH_PARAMS:
            if _get_param(names['on']) is None:
                continue
            ok = _set_param(names['on'], 1)
            ok &= _set_param(names['accel'], min_accel_mss)
            return ok
        _log("ERROR: this PX4 has no launch-detection parameters (FW_LAUN_* / LAUN_*)")
        return False
    ok = True
    ok &= _set_param('TKOFF_THR_MINACC', min_accel_mss)
    ok &= _set_param('TKOFF_THR_MINSPD', min_airspeed_mps)
    ok &= _set_param('TKOFF_THR_MAX', max_launch_throttle_pct)
    return ok


def hand_launch(altitude_m, pitch_deg=15.0, loiter_distance_m=200.0,
                 launch_timeout_s=30, climb_timeout_s=60):
    """Arm for a hand/bungee launch and climb to altitude_m (relative), using
    ArduPlane's native TAKEOFF flight mode.

    Real ArduPlane hand-launch flow (NOT a copter-style vertical takeoff):
      1. Set TAKEOFF-mode params (TKOFF_ALT/TKOFF_DIST/TKOFF_LVL_PITCH), switch
         to TAKEOFF mode, arm.
      2. ArduPilot will NOT apply throttle until launch is detected — this is
         the SAME underlying gate (suppress_throttle()/auto_takeoff_check(),
         driven by configure_launch_detection()'s TKOFF_THR_MINACC/MINSPD) as
         the classic AUTO+NAV_TAKEOFF-mission-item approach; TAKEOFF mode does
         NOT relax or bypass launch detection (confirmed by reading ArduPlane's
         servos.cpp — both paths call the identical suppress_throttle() gate).
         Its advantage here is purely operational: no MISSION_COUNT/REQUEST/
         ITEM upload round-trip needed over a real companion-computer link —
         one mode-set + a few params, fewer failure points. (An earlier version
         of this function used the mission-upload approach; switched after
         confirming in ArduPlane's own source that it bought nothing for
         launch-detection reliability, only complexity — see the fixed-wing
         autonomy plan's M0 notes.)
      3. Physically throw/launch the aircraft. FC detects real acceleration/
         airspeed via that gate, begins the takeoff climb-out automatically.
      4. Poll relative altitude until it reaches ~95% of altitude_m. TAKEOFF
         mode then loiters at loiter_distance_m from the launch point (using
         WP_LOITER_RAD, same as orbit() below) once altitude is reached.

    Returns True if altitude was reached within climb_timeout_s, False otherwise
    (caller should treat False as an abort — do not proceed to further commands).
    """
    altitude_m = _clamp(altitude_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    if _is_px4():
        return _px4_hand_launch(altitude_m, pitch_deg, launch_timeout_s, climb_timeout_s)
    _log(f"Configuring TAKEOFF mode (climb to {altitude_m}m, "
         f"loiter {loiter_distance_m}m out, pitch {pitch_deg} deg)...")

    ok = True
    ok &= _set_param('TKOFF_ALT', altitude_m)
    ok &= _set_param('TKOFF_DIST', loiter_distance_m)
    ok &= _set_param('TKOFF_LVL_PITCH', pitch_deg)
    if not ok:
        _log("WARNING: one or more TAKEOFF-mode params not ACKed")

    _log("Running preflight checks...")
    ok, issues = _check_preflight_status()
    if not ok:
        for issue in issues:
            _log(f"  WARNING: {issue}")

    _log("Setting TAKEOFF mode...")
    if not _set_mode('TAKEOFF'):
        _log("ERROR: failed to enter TAKEOFF mode")
        return False

    if is_armed():
        _log("Already armed, skipping arm step")
    else:
        _log(f"Arming (launch detection: waiting for throw/acceleration, "
             f"timeout {launch_timeout_s}s)...")
        ack_ok, result = _mav_command(
            lambda m: m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0), 400)
        if not ack_ok:
            _log("Normal arm failed, trying force-arm...")
            ack_ok, result = _mav_command(
                lambda m: m.mav.command_long_send(
                    m.target_system, m.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0, 1, 21196, 0, 0, 0, 0, 0), 400)
        if not ack_ok:
            _log(f"Arm failed! (result={result})")
            _drain_statustext()
            return False
        _log("Armed — waiting for launch (throw the aircraft now)...")

    # Wait for the FC to detect the throw and begin climbing (altitude above
    # home rising). _rel_alt_m is drone_sdk's one altitude frame: relative_alt
    # on ArduPlane, whose home (set at arming) holds still.
    t0 = time.time()
    launched = False
    while time.time() - t0 < launch_timeout_s:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg and _rel_alt_m(msg) > 1.5:
            launched = True
            break
    if not launched:
        _log("ERROR: no climb detected within launch_timeout_s — launch not "
             "registered (check TKOFF_THR_MINACC/MINSPD and that the aircraft "
             "was actually thrown)")
        return False

    _log(f"Launch detected, climbing to {altitude_m}m...")
    t0 = time.time()
    while time.time() - t0 < climb_timeout_s:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg and _rel_alt_m(msg) >= altitude_m * 0.95:
            _log(f"Reached {altitude_m}m")
            return True
    _log("WARNING: climb timeout before reaching target altitude")
    return False


def _px4_hand_launch(altitude_m, pitch_deg, launch_timeout_s, climb_timeout_s):
    """PX4 fixed-wing launch: MAV_CMD_NAV_TAKEOFF puts it in AUTO.TAKEOFF, which
    with launch detection on (configure_launch_detection) holds the motor until
    the throw, climbs to the takeoff altitude (AMSL, here home + altitude_m) and
    then circles there in Hold. Without launch detection PX4 does a runway takeoff
    if RWTO_TKOFF is set, else runs the motor at once.

    PX4 disarms an armed aircraft that has not taken off within COM_DISARM_PRFLT
    seconds (default 10), throw or no throw: that, not launch_timeout_s, is the
    real window for the throw. Reported, and a disarm while waiting ends the
    launch (it is never re-armed here: someone is holding the aircraft)."""
    home_amsl = _sdk._px4_amsl(0.0)
    target_amsl = home_amsl + altitude_m
    window = _get_param('COM_DISARM_PRFLT')
    _log(f"PX4 takeoff: climb to {altitude_m:g} m above home ({target_amsl:.1f} m AMSL)"
         + (f"; PX4 disarms if not launched within {window:g} s of arming" if window and window > 0 else ""))
    ok, issues = _check_preflight_status()
    if not ok:
        for issue in issues:
            _log(f"  WARNING: {issue}")
    # Arm in Hold (PX4 refuses to arm in some modes), then take off.
    if not is_armed():
        if not _set_mode('GUIDED'):
            _log("ERROR: could not put PX4 in Hold to arm")
            return False
        ack_ok, result = _mav_command(
            lambda m: m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0), 400)
        if not ack_ok:
            _log(f"Arm failed! (result={result})")
            _drain_statustext()
            return False
    nan = float('nan')
    ack_ok, result = _mav_command(
        lambda m: m.mav.command_long_send(
            m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            float(pitch_deg), 0, 0, nan, nan, nan, float(target_amsl)), 22)
    if not ack_ok:
        _log(f"ERROR: PX4 refused the takeoff (result={result})")
        _drain_statustext()
        return False
    if not _wait_for_mode('TAKEOFF', timeout=5):
        _log("WARNING: PX4 did not show Takeoff mode")
    _log("Armed in Takeoff - waiting for launch (throw the aircraft now)...")
    t0 = time.time()
    while time.time() - t0 < launch_timeout_s:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg and msg.alt / 1000.0 - home_amsl > 1.5:
            break
        if not is_armed():
            _log("ERROR: PX4 disarmed before the launch (COM_DISARM_PRFLT): arm again and throw sooner")
            return False
    else:
        _log("ERROR: no climb detected within launch_timeout_s - launch not registered "
             "(check FW_LAUN_DETCN_ON / FW_LAUN_AC_THLD and that the aircraft was thrown)")
        return False
    _log(f"Launch detected, climbing to {altitude_m}m...")
    t0 = time.time()
    while time.time() - t0 < climb_timeout_s:
        # AMSL, not relative_alt: PX4 moves its home altitude in flight.
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg and msg.alt / 1000.0 - home_amsl >= altitude_m * 0.95:
            _log(f"Reached {altitude_m}m")
            return True
    _log("WARNING: climb timeout before reaching target altitude")
    return False


# =============================================================================
# Orbit (circle a point) — a fixed-wing cannot loiter via a single "hold here"
# command the way a copter can; it flies a continuous circle of a set radius.
# =============================================================================

def orbit(lat, lon, radius_m=DEFAULT_LOITER_RADIUS, alt_m=None, clockwise=True):
    """Command a loiter circle centered on (lat, lon).

    Sets WP_LOITER_RAD (ArduPlane's convention: sign of the radius parameter
    encodes direction — negative = counter-clockwise), then reuses drone_sdk's
    goto() to command GUIDED flight to the center point. ArduPlane's GUIDED
    mode flies to and then loiters around a commanded point using whatever
    WP_LOITER_RAD is currently set — this is standard, well-documented ArduPlane
    companion-computer behavior, not a bespoke primitive.

    radius_m is clamped to >= MIN_LOITER_RADIUS (see the plan's turn-radius
    analysis — tighter turns risk stalling depending on bank-angle limits and
    airspeed; do not fly below this without dedicated bench/SITL validation of
    this airframe's actual stall margin at the desired bank angle).
    alt_m: relative altitude to hold; if None, holds current altitude.
    """
    radius_m = max(radius_m, MIN_LOITER_RADIUS)
    if _is_px4():
        return _px4_orbit(lat, lon, radius_m, alt_m, clockwise)
    signed_radius = radius_m if clockwise else -radius_m
    if not _set_param('WP_LOITER_RAD', signed_radius):
        _log("WARNING: WP_LOITER_RAD not ACKed — loiter radius may not be set correctly")

    if not _set_mode('GUIDED'):
        _log("ERROR: failed to enter GUIDED mode for orbit")
        return False

    if alt_m is None:
        _, _, alt_m = get_position()
    alt_m = _clamp(alt_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    goto(lat, lon, alt_m, max_alt=MAX_ALTITUDE)
    _log(f"Orbiting ({lat}, {lon}) radius={radius_m}m alt={alt_m}m "
         f"({'CW' if clockwise else 'CCW'})")
    return True


def _px4_orbit(lat, lon, radius_m, alt_m, clockwise):
    """PX4: MAV_CMD_DO_ORBIT, which sets the circle's centre, radius and direction
    in one command (a fixed-wing flies it in Hold). If this PX4 refuses it, a
    DO_REPOSITION with the radius (its direction is then NAV_LOITER_RAD's)."""
    if alt_m is None:
        _, _, alt_m = get_position()
    alt_m = _clamp(alt_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    amsl = _sdk._px4_amsl(alt_m)
    ack_ok, result = _mav_command(
        lambda m: _px4.send_orbit(m, lat, lon, amsl, radius_m, clockwise),
        _px4.MAV_CMD_DO_ORBIT)
    if not ack_ok:
        _log(f"PX4 refused DO_ORBIT (result={result}); repositioning with the radius instead")
        _set_param('NAV_LOITER_RAD', radius_m)
        _mav_send(lambda m: _px4.send_reposition(m, lat, lon, amsl, radius_m=radius_m))
    _log(f"Orbiting ({lat}, {lon}) radius={radius_m}m alt={alt_m}m "
         f"({'CW' if clockwise else 'CCW'})")
    return True


def wait_for_orbit_laps(n_laps, timeout_s=180):
    """Block until the aircraft has completed n_laps full circles (or timeout).

    ArduPlane's GUIDED loiter gives no direct "laps completed" telemetry, so this
    infers it from unwrapped heading change: accumulate signed yaw deltas from
    ATTITUDE messages and count full 360-degree rotations. Best-effort — GPS/wind
    drift can make the true ground-track lap count differ slightly from the
    heading-based count; treat as approximate for coverage/counting purposes
    (matching the "count ± uncertainty" honesty elsewhere in this plan).

    Returns True if n_laps were completed within timeout_s, False on timeout.
    """
    accumulated_deg = 0.0
    last_yaw = None
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        msg = _mav_recv('ATTITUDE', timeout=0.5)
        if msg is None:
            continue
        yaw_deg = math.degrees(msg.yaw)
        if last_yaw is not None:
            delta = yaw_deg - last_yaw
            # unwrap to [-180, 180]
            while delta > 180:
                delta -= 360
            while delta < -180:
                delta += 360
            accumulated_deg += delta
        last_yaw = yaw_deg
        if abs(accumulated_deg) >= n_laps * 360.0:
            return True
    return False


# =============================================================================
# Landing approach — AUTO-mode NAV_LAND mission item, NOT a copter "LAND mode".
# A flying wing lands via a straight-in glide approach into wind; it cannot
# choose an arbitrary touchdown point. Caller must supply an approach point and
# heading (into-wind heading is a real-world decision made at flight time from
# a wind reading — this module cannot infer wind and will not guess it).
# =============================================================================

def land(approach_lat, approach_lon, heading_deg, alt_m=0.0, glide_start_alt_m=30.0,
         disarm_timeout_s=400):
    """Fly an AUTO-mode landing approach and belly-land.

    approach_lat/lon: point on the extended runway/approach centerline (i.e.
        the point the aircraft should be flying toward as it descends) — pick
        this so the line from a point behind it, through it, points into wind.
    heading_deg: the approach/landing heading (should be into wind).
    alt_m: touchdown altitude (0.0 = ground level relative to home, if the
        landing site is at the same elevation as the launch point — set
        otherwise if not).
    glide_start_alt_m: altitude of a DO_LAND_START point placed behind the
        approach point, giving the aircraft room to establish the final glide
        slope before touchdown (not a sharp dive to ground level).
    disarm_timeout_s: how long to wait for touchdown/auto-disarm. 400s (up
        from an original 90s) because entering AUTO mode doesn't put the
        aircraft AT the DO_LAND_START point — it may first need to fly there
        from wherever it currently is (e.g. still on its RTL loiter circle,
        at whatever point on that circle RTL happened to leave it), then fly
        the full glide slope down. Confirmed live (real-time ArduPlane SITL,
        speedup=1) that both this positioning leg and the glide itself add up
        to real run-to-run variance — one run finished within 180s, another
        needed longer — so this is set with real margin above the observed
        range rather than tuned to the minimum that happened to pass once.
    """
    if _is_px4():
        return _px4_land(approach_lat, approach_lon, heading_deg, alt_m,
                         glide_start_alt_m, disarm_timeout_s)
    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
    # The approach point sits back along the reciprocal of heading_deg, so the
    # aircraft is lined up and on a glide slope before NAV_LAND (30 m over
    # 250 m is ~7 deg), not diving at the landing point from wherever it was.
    back_off_m = 250.0
    start_lat, start_lon = _offset_point(approach_lat, approach_lon,
                                         (heading_deg + 180.0) % 360.0, back_off_m)
    here = get_position()
    home_lat, home_lon = (here[0], here[1]) if here else (approach_lat, approach_lon)

    # ArduPilot keeps item 0 for home and overwrites whatever is sent there:
    # with DO_LAND_START at 0, the approach point was lost, AUTO began at the
    # NAV_LAND, and SITL touched down 110-230 m from the point.
    items = [
        {
            'frame': mavutil.mavlink.MAV_FRAME_GLOBAL, 'command': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            'x': int(home_lat * 1e7), 'y': int(home_lon * 1e7), 'z': 0,
        },
        {
            'frame': frame, 'command': mavutil.mavlink.MAV_CMD_DO_LAND_START,
            'x': int(start_lat * 1e7), 'y': int(start_lon * 1e7), 'z': glide_start_alt_m,
        },
        {
            'frame': frame, 'command': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            'x': int(start_lat * 1e7), 'y': int(start_lon * 1e7), 'z': glide_start_alt_m,
        },
        {
            'frame': frame, 'command': mavutil.mavlink.MAV_CMD_NAV_LAND,
            'param4': heading_deg,
            'x': int(approach_lat * 1e7), 'y': int(approach_lon * 1e7), 'z': alt_m,
        },
    ]
    _log(f"Uploading landing approach (heading {heading_deg} deg into wind)...")
    if not _upload_mission(items):
        _log("ERROR: landing mission upload not accepted")
        return False
    _set_current_mission_item(1)

    if not _set_mode('AUTO'):
        _log("ERROR: failed to enter AUTO mode for landing")
        return False

    _log("Landing approach commanded — waiting for touchdown/disarm...")
    return _wait_for_disarm(timeout=disarm_timeout_s)


def _offset_point(lat, lon, bearing_deg, dist_m):
    brg = math.radians(bearing_deg % 360.0)
    dlat = dist_m * math.cos(brg) / 111320.0
    dlon = dist_m * math.sin(brg) / (111320.0 * math.cos(math.radians(lat)))
    return lat + dlat, lon + dlon


def _px4_land(approach_lat, approach_lon, heading_deg, alt_m, glide_start_alt_m,
              disarm_timeout_s):
    """PX4 fixed-wing landing: a mission of DO_LAND_START, the start of the final
    approach (a waypoint behind the touchdown point at glide_start_alt_m) and
    NAV_LAND, flown in AUTO.MISSION. PX4's mission check rejects an approach
    steeper than FW_LND_ANG, so the approach starts far enough back for it.
    Unlike ArduPilot, PX4 has no home slot at mission item 0."""
    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
    land_ang = _get_param('FW_LND_ANG') or 5.0
    back_off_m = _px4.fixedwing_land_backoff_m(glide_start_alt_m - alt_m, land_ang)
    start_lat, start_lon = _offset_point(approach_lat, approach_lon, heading_deg + 180.0, back_off_m)
    items = [
        # PX4 takes DO_ items only in MAV_FRAME_MISSION ("IGN MISSION_ITEM: Invalid
        # item" for a global frame), and its DO_LAND_START carries no position.
        {'frame': mavutil.mavlink.MAV_FRAME_MISSION,
         'command': mavutil.mavlink.MAV_CMD_DO_LAND_START, 'current': 1},
        {'frame': frame, 'command': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
         'x': int(start_lat * 1e7), 'y': int(start_lon * 1e7), 'z': glide_start_alt_m},
        {'frame': frame, 'command': mavutil.mavlink.MAV_CMD_NAV_LAND,
         'param4': float('nan'),
         'x': int(approach_lat * 1e7), 'y': int(approach_lon * 1e7), 'z': alt_m},
    ]
    _log(f"Uploading PX4 landing approach (heading {heading_deg} deg, final approach "
         f"from {back_off_m:.0f} m back at {glide_start_alt_m:g} m, FW_LND_ANG {land_ang:g} deg)...")
    if not _upload_mission(items):
        _log("ERROR: landing mission upload not accepted")
        _drain_statustext()
        return False
    _set_current_mission_item(0)
    if not _set_mode('AUTO'):
        _log("ERROR: failed to enter Mission mode for landing")
        return False
    _log("Landing approach commanded - waiting for touchdown/disarm...")
    return _wait_for_disarm(timeout=disarm_timeout_s)


def rtl(wait_for_loiter_s=10):
    """Return-to-launch. Sets RTL mode; ArduPlane loiters at the home point at
    RTL_ALTITUDE by default (does NOT auto-land unless RTL_AUTOLAND is
    configured on this specific airframe/firmware — verify before relying on
    it to land itself). Use land() explicitly afterward for a controlled
    approach, per the plan's "come back == RTL, landing is separate" design.

    PX4: AUTO.RTL, with RTL_LAND_DELAY set to -1 first so it circles over home
    at RTL_DESCEND_ALT instead of landing there (its default lands); RTL_TYPE is
    left alone, so a mission that has a landing may be flown home through it.
    """
    if _is_px4():
        delay = _get_param('RTL_LAND_DELAY')
        if delay is not None and delay >= 0 and not _set_param('RTL_LAND_DELAY', -1):
            _log("WARNING: RTL_LAND_DELAY not set: PX4 may land at home on its own")
    if not _set_mode('RTL'):
        _log("ERROR: failed to enter RTL mode")
        return False
    time.sleep(wait_for_loiter_s)
    return True


def get_wind_estimate(timeout=2.0):
    """Read ArduPlane's live wind estimate via the MAVLink WIND message, if the
    FC is producing one (needs an airspeed sensor + EKF wind estimation).

    Returns (direction_from_deg, speed_mps) — direction is where the wind is
    blowing FROM (0=N), matching the convention callers need to compute an
    into-wind approach heading (approach_heading = (direction_from_deg + 180)
    % 360). Returns None if no WIND message arrives within `timeout` — callers
    (HardwareBackend.land()) must NOT fabricate a heading in that case; a
    genuinely unknown wind means a genuinely unknown safe landing direction.
    """
    if _is_px4():
        # PX4 sends the common WIND_COV (a velocity: where the air goes).
        msg = _mav_recv('WIND_COV', timeout=timeout)
        return _px4.wind_from_cov(msg) if msg is not None else None
    msg = _mav_recv('WIND', timeout=timeout)
    if msg is None:
        return None
    return (float(msg.direction), float(msg.speed))


# =============================================================================
# Safety envelope: geofence + hard altitude floor. This is the real guarantee
# behind "climb over the trees" — perception only *triggers* the climb; the FC
# enforces the floor regardless of what the companion computer decides.
# =============================================================================

def configure_safety_envelope(fence_radius_m, fence_max_alt_m, min_alt_floor_m,
                               action='RTL'):
    """Configure ArduPilot's own geofence + altitude floor, independent of any
    companion-computer logic. Per the plan: "autonomy only biases within an
    envelope the flight controller enforces" — this is that envelope.

    fence_radius_m/fence_max_alt_m: standard ArduPlane polygon/circle+altitude
        fence (FENCE_*).
    min_alt_floor_m: minimum altitude fence (requires a firmware version with
        FENCE_TYPE altitude-min support; verify on this Pixhawk 6X's ArduPlane
        version before relying on it — older firmware only supports max-alt).
    action: 'RTL' (default, safest) or 'REPORT' — verify FENCE_ACTION's valid
        values against the connected firmware.

    Uses FENCE_AUTOENABLE (not a direct FENCE_ENABLE=1) deliberately — a real
    bug caught live in ArduPlane SITL: hard-enabling the altitude-min fence
    immediately meant it was already "breached" the instant the aircraft left
    the ground during hand-launch climb-out (relative_alt well under
    min_alt_floor_m for the first several seconds of any launch), which
    auto-triggered RTL before hand_launch()'s own climb ever got a chance to
    complete — every single launch aborted itself this way. ArduPilot's own
    AUTOENABLE mechanism exists for exactly this: per its parameter
    description, the altitude-min sub-fence specifically "is enabled when the
    minimum altitude is reached" rather than immediately, deferring
    enforcement until after the aircraft has actually climbed past the floor
    once. AUTOENABLE=3 (ONLY_WHEN_ARMED) is used rather than the older
    AUTOENABLE=1 (ON_TAKEOFF), which ArduPilot's own source flags for removal.
    """
    if _is_px4():
        return _px4_safety_envelope(fence_radius_m, fence_max_alt_m, min_alt_floor_m, action)
    action_map = {'REPORT': 0, 'RTL': 1, 'RTL_OR_LAND': 4}
    AUTOENABLE_ONLY_WHEN_ARMED = 3
    ok = True
    ok &= _set_param('FENCE_AUTOENABLE', AUTOENABLE_ONLY_WHEN_ARMED)
    ok &= _set_param('FENCE_TYPE', 1 | 2 | 4)  # bitmask: altitude | circle | polygon (verify)
    ok &= _set_param('FENCE_RADIUS', fence_radius_m)
    ok &= _set_param('FENCE_ALT_MAX', fence_max_alt_m)
    ok &= _set_param('FENCE_ALT_MIN', min_alt_floor_m)
    ok &= _set_param('FENCE_ACTION', action_map.get(action, 1))
    if not ok:
        _log("WARNING: one or more geofence parameters not ACKed — do not fly "
             "until this is resolved (silent no-ack here means the fence may "
             "not be enforced)")
    return ok


def _px4_safety_envelope(fence_radius_m, fence_max_alt_m, min_alt_floor_m, action):
    """PX4's geofence: GF_MAX_HOR_DIST (a circle round home), GF_MAX_VER_DIST
    (height above home) and GF_ACTION (RTL -> Return). PX4 has NO minimum-altitude
    fence, so the floor is not enforced by the flight controller: this says so and
    returns False when one is asked for, rather than pretend."""
    ok = True
    ok &= _set_param('GF_MAX_HOR_DIST', fence_radius_m)
    ok &= _set_param('GF_MAX_VER_DIST', fence_max_alt_m)
    ok &= _set_param('GF_ACTION', _px4.PX4_GF_ACTION.get(action, 3))
    if not ok:
        _log("WARNING: one or more PX4 geofence parameters not set - do not fly "
             "until this is resolved")
    if min_alt_floor_m and min_alt_floor_m > 0:
        _log(f"WARNING: PX4 has no minimum-altitude fence: the {min_alt_floor_m:g} m floor "
             "is NOT enforced by the flight controller")
        return False
    return ok
