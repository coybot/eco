"""PX4 and ArduPilot side by side, as pure helpers (no I/O, testable without a flight controller).

The SDKs speak ArduPilot's vocabulary: GUIDED, BRAKE, LAND, RTL, TAKEOFF, HOLD... PX4
has no such modes and encodes its mode in HEARTBEAT.custom_mode as
(sub_mode << 24) | (main_mode << 16). This module translates both ways, so the
rest of the code keeps using the ArduPilot names ("logical" modes).

The translation depends on the vehicle family (copter, plane, vtol, rover), read
from HEARTBEAT.type (MAV_TYPE), the way ArduPilot's own mode numbers do:

    every family  GUIDED / BRAKE / LOITER / HOLD <-> PX4 AUTO.LOITER (Hold). An
                  onboard computer steers PX4 in Hold with MAV_CMD_DO_REPOSITION
                  (a plane circles the point), or streams velocity setpoints in
                  Offboard (also shown as GUIDED).
                  LAND, RTL, AUTO <-> AUTO.LAND, AUTO.RTL, AUTO.MISSION
    copter        STABILIZE / ALT_HOLD / POSHOLD <-> STABILIZED / ALTCTL / POSCTL
    plane, vtol   TAKEOFF <-> AUTO.TAKEOFF (and AUTO.VTOL_TAKEOFF)
                  FBWA / FBWB / CRUISE <-> STABILIZED / ALTCTL / POSCTL
    vtol          QLOITER / QLAND / QRTL / QHOVER / QSTABILIZE <-> Hold / Land /
                  Return / ALTCTL / STABILIZED. PX4 keeps the hover/wing state
                  apart from the mode: change it with MAV_CMD_DO_VTOL_TRANSITION.
    rover         STEERING <-> STABILIZED; PX4 rovers have no LAND or TAKEOFF.

It also holds the few other places where the two autopilots differ on the wire:
ArduPilot mode numbers for the VTOL MAV_TYPEs pymavlink has no table for, PX4's
orbit and reposition commands, its wind message, geofence and launch parameters.
"""
import math

AUTOPILOT_ARDUPILOT = 3    # MAV_AUTOPILOT_ARDUPILOTMEGA
AUTOPILOT_PX4 = 12         # MAV_AUTOPILOT_PX4
FC_AUTOPILOTS = (AUTOPILOT_ARDUPILOT, AUTOPILOT_PX4)

MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_CMD_DO_REPOSITION = 192
MAV_CMD_DO_ORBIT = 34
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_DO_VTOL_TRANSITION = 3000
MAV_VTOL_STATE_MC = 3
MAV_VTOL_STATE_FW = 4

# --------------------------------------------------------------------------- families
FAMILY_COPTER = 'copter'
FAMILY_PLANE = 'plane'
FAMILY_VTOL = 'vtol'
FAMILY_ROVER = 'rover'
FAMILIES = (FAMILY_COPTER, FAMILY_PLANE, FAMILY_VTOL, FAMILY_ROVER)

# MAV_TYPE
COPTER_TYPES = frozenset((2, 3, 4, 13, 14, 15, 29, 35))   # quad coax heli hexa octo tri dodeca deca
PLANE_TYPES = frozenset((1,))                              # fixed wing
VTOL_TYPES = frozenset((19, 20, 21, 22, 23, 24, 25))       # tailsitter duo/quad, tiltrotor, standard, tailsitter, tiltwing
ROVER_TYPES = frozenset((10, 11))                          # ground rover, surface boat

# config.yaml vehicle_type -> family (the config is only a hint: HEARTBEAT.type wins,
# except that an ArduPlane QuadPlane may report itself as a plain fixed wing).
_CONFIG_FAMILY = {
    'quadcopter': FAMILY_COPTER, 'quad': FAMILY_COPTER, 'copter': FAMILY_COPTER,
    'multirotor': FAMILY_COPTER, 'hexacopter': FAMILY_COPTER,
    'fixedwing': FAMILY_PLANE, 'plane': FAMILY_PLANE, 'fixed_wing': FAMILY_PLANE,
    'vtol': FAMILY_VTOL, 'quadplane': FAMILY_VTOL, 'tiltrotor': FAMILY_VTOL, 'cruza': FAMILY_VTOL,
    'rover': FAMILY_ROVER, 'ugv': FAMILY_ROVER, 'boat': FAMILY_ROVER,
}


def vehicle_family(mav_type, configured=None):
    """'copter' | 'plane' | 'vtol' | 'rover' from HEARTBEAT.type.

    configured: config.yaml's vehicle_type, used when the heartbeat does not
    settle it: an unknown MAV_TYPE, or an ArduPlane QuadPlane, which reports
    MAV_TYPE_FIXED_WING unless Q_MAV_TYPE says otherwise."""
    hint = _CONFIG_FAMILY.get(str(configured).lower()) if configured else None
    try:
        t = int(mav_type)
    except (TypeError, ValueError):
        t = None
    if t in VTOL_TYPES:
        return FAMILY_VTOL
    if t in PLANE_TYPES:
        return FAMILY_VTOL if hint == FAMILY_VTOL else FAMILY_PLANE
    if t in ROVER_TYPES:
        return FAMILY_ROVER
    if t in COPTER_TYPES:
        return FAMILY_COPTER
    return hint or FAMILY_COPTER


def is_fc_autopilot(autopilot):
    return autopilot in FC_AUTOPILOTS


# --------------------------------------------------------------------------- PX4 modes
# px4_custom_mode.h main modes
PX4_MANUAL, PX4_ALTCTL, PX4_POSCTL, PX4_AUTO, PX4_ACRO, PX4_OFFBOARD, PX4_STABILIZED = 1, 2, 3, 4, 5, 6, 7
# AUTO sub modes
PX4_AUTO_READY, PX4_AUTO_TAKEOFF, PX4_AUTO_LOITER, PX4_AUTO_MISSION = 1, 2, 3, 4
PX4_AUTO_RTL, PX4_AUTO_LAND, PX4_AUTO_RTGS, PX4_AUTO_FOLLOW, PX4_AUTO_PRECLAND = 5, 6, 7, 8, 9
PX4_AUTO_VTOL_TAKEOFF = 10
PX4_POSCTL_ORBIT = 1

_MAIN = {
    FAMILY_COPTER: {1: 'MANUAL', 2: 'ALT_HOLD', 3: 'POSHOLD', 4: 'AUTO', 5: 'ACRO',
                    6: 'GUIDED',          # OFFBOARD: the companion is flying it
                    7: 'STABILIZE', 8: 'RATTITUDE'},
    FAMILY_PLANE: {1: 'MANUAL', 2: 'FBWB', 3: 'CRUISE', 4: 'AUTO', 5: 'ACRO',
                   6: 'GUIDED', 7: 'FBWA', 8: 'RATTITUDE'},
    FAMILY_ROVER: {1: 'MANUAL', 3: 'POSITION', 4: 'AUTO', 5: 'ACRO',
                   6: 'GUIDED', 7: 'STEERING'},
}
_MAIN[FAMILY_VTOL] = _MAIN[FAMILY_PLANE]

_AUTO_SUB = {
    FAMILY_COPTER: {1: 'GUIDED',      # READY (armed, idle on the ground)
                    2: 'GUIDED',      # TAKEOFF: coybot's own takeoff, ends in Hold
                    3: 'GUIDED',      # LOITER / Hold
                    4: 'AUTO',        # MISSION
                    5: 'RTL',
                    6: 'LAND',
                    7: 'RTL',         # RTGS (return to ground station)
                    8: 'GUIDED',      # FOLLOW_TARGET
                    9: 'LAND',        # PRECLAND
                    10: 'GUIDED'},
    # A plane's launch is a mode of its own, as ArduPlane's TAKEOFF is: the SDK
    # waits for it to begin and then for the climb.
    FAMILY_PLANE: {1: 'GUIDED', 2: 'TAKEOFF', 3: 'GUIDED', 4: 'AUTO', 5: 'RTL', 6: 'LAND',
                   7: 'RTL', 8: 'GUIDED', 9: 'LAND', 10: 'TAKEOFF'},
    FAMILY_ROVER: {1: 'GUIDED', 2: 'GUIDED', 3: 'GUIDED', 4: 'AUTO', 5: 'RTL', 6: 'LAND',
                   7: 'RTL', 8: 'GUIDED'},
}
_AUTO_SUB[FAMILY_VTOL] = _AUTO_SUB[FAMILY_PLANE]

# logical mode (what the SDK asks for) -> (main_mode, sub_mode) to command
_HOLD = (PX4_AUTO, PX4_AUTO_LOITER)
_COMMAND = {
    FAMILY_COPTER: {
        'GUIDED': _HOLD, 'BRAKE': _HOLD, 'LOITER': _HOLD,
        'LAND': (4, 6),
        'RTL': (4, 5), 'SMART_RTL': (4, 5),
        'AUTO': (4, 4),
        'STABILIZE': (7, 0), 'STABILIZED': (7, 0), 'ALT_HOLD': (2, 0),
        'POSHOLD': (3, 0), 'MANUAL': (1, 0), 'ACRO': (5, 0),
    },
    FAMILY_PLANE: {
        'GUIDED': _HOLD, 'LOITER': _HOLD, 'CIRCLE': _HOLD,
        'TAKEOFF': (4, 2),
        'LAND': (4, 6), 'AUTOLAND': (4, 6),
        'RTL': (4, 5),
        'AUTO': (4, 4),
        'FBWA': (7, 0), 'STABILIZE': (7, 0), 'STABILIZED': (7, 0),
        'FBWB': (2, 0), 'CRUISE': (3, 0),
        'MANUAL': (1, 0), 'ACRO': (5, 0),
    },
    FAMILY_ROVER: {
        'GUIDED': _HOLD, 'HOLD': _HOLD, 'LOITER': _HOLD, 'BRAKE': _HOLD,
        'AUTO': (4, 4),
        'RTL': (4, 5), 'SMART_RTL': (4, 5),
        'MANUAL': (1, 0), 'ACRO': (5, 0), 'STEERING': (7, 0), 'POSITION': (3, 0),
    },
}
_COMMAND[FAMILY_VTOL] = dict(_COMMAND[FAMILY_PLANE], **{
    'QLOITER': _HOLD, 'QLAND': (4, 6), 'QRTL': (4, 5),
    'QHOVER': (2, 0), 'QSTABILIZE': (7, 0), 'QACRO': (5, 0),
})

# ArduPilot custom_mode 0, which the SDK sends as a number: STABILIZE on ArduCopter,
# MANUAL on ArduPlane and ArduRover.
_MODE_ZERO = {FAMILY_COPTER: 'STABILIZE', FAMILY_PLANE: 'MANUAL',
              FAMILY_VTOL: 'MANUAL', FAMILY_ROVER: 'MANUAL'}


def _family(family):
    return family if family in FAMILIES else FAMILY_COPTER


def px4_custom_mode(main, sub=0):
    return (int(sub) << 24) | (int(main) << 16)


def px4_main_sub(custom_mode):
    return (int(custom_mode) >> 16) & 0xFF, (int(custom_mode) >> 24) & 0xFF


def px4_is_offboard(custom_mode):
    return px4_main_sub(custom_mode)[0] == PX4_OFFBOARD


def px4_mode_name(custom_mode, family=FAMILY_COPTER):
    """HEARTBEAT.custom_mode of a PX4 vehicle -> logical mode name."""
    family = _family(family)
    main, sub = px4_main_sub(custom_mode)
    if main == PX4_AUTO:
        return _AUTO_SUB[family].get(sub, f'AUTO_{sub}')
    if main == PX4_POSCTL and sub == PX4_POSCTL_ORBIT:
        return 'CIRCLE'
    return _MAIN[family].get(main, f'MODE_{int(custom_mode)}')


def mode_name(autopilot, base_mode, custom_mode, ardupilot_name, family=FAMILY_COPTER):
    """Logical mode name. `ardupilot_name` is pymavlink's decode for ArduPilot."""
    if autopilot == AUTOPILOT_PX4:
        return px4_mode_name(custom_mode, family)
    return ardupilot_name


def _logical(mode, family):
    if mode == 0:
        return _MODE_ZERO[family]
    return str(mode).upper()


def command_mode(mode, family=FAMILY_COPTER):
    """Logical mode name -> (main_mode, sub_mode) for PX4, or None if PX4 has no such
    mode for this family. Accepts the numeric 0 the SDK uses for ArduPilot's mode 0."""
    family = _family(family)
    return _COMMAND[family].get(_logical(mode, family))


def expected_mode(autopilot, mode, family=FAMILY_COPTER):
    """The logical name the heartbeat shows once a request for `mode` has taken effect.
    On PX4 several requests land in one mode (GUIDED, BRAKE and LOITER are all Hold),
    so this is the decode of what the request commands."""
    family = _family(family)
    if autopilot == AUTOPILOT_PX4:
        mm = command_mode(mode, family)
        if mm is None:
            return _logical(mode, family) if mode == 0 else mode
        return px4_mode_name(px4_custom_mode(*mm), family)
    if mode == 0:
        return _MODE_ZERO[family]
    return mode


def send_set_mode(conn, mode, family=FAMILY_COPTER):
    """Request `mode` from a PX4 vehicle via MAV_CMD_DO_SET_MODE. Returns False
    if PX4 has no equivalent of it for this family."""
    mm = command_mode(mode, family)
    if mm is None:
        return False
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        MAV_CMD_DO_SET_MODE,
        0, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mm[0], mm[1], 0, 0, 0, 0)
    return True


def send_offboard_mode(conn):
    """Request PX4 Offboard. It is only granted once a setpoint stream is running."""
    conn.mav.command_long_send(
        conn.target_system, conn.target_component, MAV_CMD_DO_SET_MODE,
        0, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_OFFBOARD, 0, 0, 0, 0, 0)


# --------------------------------------------------------------------------- ArduPilot modes
# pymavlink's AP_MAV_TYPE_MODE_MAP has ArduPlane's table for MAV_TYPE 1, 19, 20 and 21
# but not for the other VTOL types a QuadPlane can report (Q_MAV_TYPE 22-25): mode
# changes by name failed and every mode read "Mode(n)".
def ardupilot_mode_map(mav_type):
    """{number: name} for an ArduPilot vehicle of this MAV_TYPE, or None."""
    from pymavlink import mavutil
    t = int(mav_type) if mav_type is not None else None
    table = mavutil.mode_mapping_bynumber(t) if t is not None else None
    if table is None and t in VTOL_TYPES:
        table = mavutil.mode_mapping_bynumber(1)   # ArduPlane
    return table


def ardupilot_mode_number(mav_type, name):
    """ArduPilot custom_mode for `name` on this MAV_TYPE, or None."""
    table = ardupilot_mode_map(mav_type) or {}
    for number, n in table.items():
        if n == str(name).upper():
            return number
    return None


# --------------------------------------------------------------------------- PX4 commands
def home_amsl_m(global_position_int):
    """Altitude (m, AMSL) of the PX4/ArduPilot home reference, from a
    GLOBAL_POSITION_INT: AMSL altitude minus altitude above home."""
    return (global_position_int.alt - global_position_int.relative_alt) / 1000.0


MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3


def send_reposition(conn, lat, lon, alt_amsl_m, yaw_rad=math.nan, radius_m=0.0,
                    frame=MAV_FRAME_GLOBAL, speed_mps=-1.0):
    """Fly a vehicle to a point (MAV_CMD_DO_REPOSITION, which also puts it in
    Hold so it stays there: a copter hovers, a plane circles it). PX4 reads the
    altitude as AMSL. `yaw_rad` is the heading to hold (radians, 0 = north,
    clockwise); NaN leaves it to PX4. `radius_m` is a plane's loiter radius
    (0 = its default, NAV_LOITER_RAD). `speed_mps` is the ground speed to fly
    there at; -1 leaves PX4's default.

    ArduPlane takes it too, and needs it: its GUIDED mode reads only the
    altitude of a SET_POSITION_TARGET_GLOBAL_INT. There pass
    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT with the altitude above home."""
    conn.mav.command_int_send(
        conn.target_system, conn.target_component,
        frame,                   # lat/lon in 1e7 deg; z AMSL (GLOBAL) or above home
        MAV_CMD_DO_REPOSITION, 0, 0,
        float(speed_mps),        # ground speed: -1 = the vehicle default
        1,                       # MAV_DO_REPOSITION_FLAGS_CHANGE_MODE
        float(radius_m),         # loiter radius (planes): 0 = default
        float(yaw_rad),          # yaw: NaN = unchanged
        int(round(lat * 1e7)), int(round(lon * 1e7)), float(alt_amsl_m))


def send_orbit(conn, lat, lon, alt_amsl_m, radius_m, clockwise=True, speed_mps=math.nan):
    """Circle a point (MAV_CMD_DO_ORBIT): PX4's way to set the circle's radius and
    direction, which DO_REPOSITION cannot. The sign of the radius is the direction
    (positive = clockwise). Altitude AMSL."""
    r = abs(float(radius_m)) * (1.0 if clockwise else -1.0)
    conn.mav.command_int_send(
        conn.target_system, conn.target_component,
        0,                       # MAV_FRAME_GLOBAL
        MAV_CMD_DO_ORBIT, 0, 0,
        r, float(speed_mps),
        math.nan,                # yaw behaviour: the vehicle default
        0.0,                     # orbits: 0 = forever
        int(round(lat * 1e7)), int(round(lon * 1e7)), float(alt_amsl_m))


def send_vtol_transition(conn, to_fixed_wing):
    """MAV_CMD_DO_VTOL_TRANSITION, which ArduPlane and PX4 both take."""
    conn.mav.command_long_send(
        conn.target_system, conn.target_component, MAV_CMD_DO_VTOL_TRANSITION, 0,
        MAV_VTOL_STATE_FW if to_fixed_wing else MAV_VTOL_STATE_MC, 0, 0, 0, 0, 0, 0)


def body_to_local_ned(vx_fwd, vy_right, yaw_rad):
    """Body (forward, right) velocity -> local NED (north, east) at heading yaw_rad
    (0 = north, clockwise). ArduPilot rotates a MAV_FRAME_BODY_NED setpoint itself;
    PX4's Offboard is fed in the local frame."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return vx_fwd * c - vy_right * s, vx_fwd * s + vy_right * c


def wind_from_cov(wind_cov):
    """PX4's WIND_COV (wind_x north, wind_y east: the way the air MOVES, m/s) ->
    (direction_from_deg, speed_mps), the convention of ArduPilot's WIND message.
    None if PX4 has no estimate (NaN)."""
    wn, we = float(wind_cov.wind_x), float(wind_cov.wind_y)
    if not (math.isfinite(wn) and math.isfinite(we)):
        return None
    speed = math.hypot(wn, we)
    direction_from = math.degrees(math.atan2(-we, -wn)) % 360.0
    return direction_from, speed


# --------------------------------------------------------------------------- parameters
# Fixed-wing launch detection. PX4 v1.15 renamed LAUN_* to FW_LAUN_*; both are tried.
PX4_LAUNCH_PARAMS = (
    {'on': 'FW_LAUN_DETCN_ON', 'accel': 'FW_LAUN_AC_THLD', 'time': 'FW_LAUN_AC_T',
     'motor_delay': 'FW_LAUN_MOT_DEL'},
    {'on': 'LAUN_ALL_ON', 'accel': 'LAUN_CAT_A', 'time': 'LAUN_CAT_T',
     'motor_delay': 'LAUN_CAT_MDEL'},
)

# Geofence: ArduPilot FENCE_ACTION values -> PX4 GF_ACTION values.
# ArduPilot 0 report, 1 RTL (or land), 4 brake/RTL-or-land; PX4 1 warning, 3 return, 5 land.
PX4_GF_ACTION = {'REPORT': 1, 'HOLD': 2, 'RTL': 3, 'RTL_OR_LAND': 3, 'LAND': 5}


def fixedwing_land_backoff_m(glide_alt_m, land_angle_deg, minimum_m=150.0):
    """How far back from the touchdown point the final approach must start so the
    glide is no steeper than PX4's FW_LND_ANG (its mission check rejects a landing
    that is): glide_alt / tan(angle), with 10 % margin."""
    ang = max(1.0, float(land_angle_deg))
    return max(minimum_m, 1.1 * float(glide_alt_m) / math.tan(math.radians(ang)))


# PX4 sends integer parameters BYTEWISE in PARAM_VALUE/PARAM_SET's float field (the
# int's own four bytes); ArduPilot casts them to float. A PX4 INT32 written as a
# REAL32 1.0 lands as 1065353216.
PX4_INT_PARAM_TYPES = {1: 'B', 2: 'b', 3: 'H', 4: 'h', 5: 'I', 6: 'i'}   # MAV_PARAM_TYPE_(U)INT8..32
MAV_PARAM_TYPE_REAL32 = 9


def px4_param_decode(param_value, param_type):
    """A PX4 PARAM_VALUE's value as a number."""
    import struct
    fmt = PX4_INT_PARAM_TYPES.get(int(param_type))
    if fmt is None:
        return float(param_value)
    raw = struct.pack('<f', float(param_value))
    return float(struct.unpack('<' + fmt, raw[:struct.calcsize(fmt)])[0])


def px4_param_encode(value, param_type):
    """The float to put in PARAM_SET.param_value so PX4 stores `value`."""
    import struct
    fmt = PX4_INT_PARAM_TYPES.get(int(param_type))
    if fmt is None:
        return float(value)
    raw = struct.pack('<' + fmt, int(round(float(value))))
    return struct.unpack('<f', raw.ljust(4, b'\x00'))[0]
