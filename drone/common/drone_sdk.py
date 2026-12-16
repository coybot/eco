"""
Drone SDK - High-level interface for ArduPilot via pymavlink

This module provides simple functions for drone control that can be
called from LLM-generated code. Includes camera capture and cloud upload.

SAFETY: All movement commands are clamped to safe limits defined below.
"""

import collections
import time
import math
import os
import json
import tempfile
import threading
import logging
import sys
from pathlib import Path
from pymavlink import mavutil

try:
    import battery as _battery
except ImportError:  # installed as a package
    from . import battery as _battery
def _tolerant_add_message(messages, mtype, msg, _orig=getattr(mavutil, 'add_message', None)):
    """pymavlink 2.4.49's per-system message cache raises TypeError ('NoneType'
    object does not support item assignment) when a message type it first
    cached without instance data arrives again with one; seen on a PX4
    CubeOrange, where it escaped recv_match and aborted arm() mid-command.
    The cache is only a convenience, so keep the newest message instead."""
    try:
        _orig(messages, mtype, msg)
    except TypeError:
        messages[mtype] = msg


if getattr(mavutil, 'add_message', None) is not None:
    mavutil.add_message = _tolerant_add_message

try:
    import px4_compat as _px4
except ImportError:  # installed as a package
    from . import px4_compat as _px4
try:
    import pilot_override as _pilot_override
except ImportError:  # installed as a package
    from . import pilot_override as _pilot_override

# Set up logging to go to both stdout (captured by daemon) and stderr (goes to journald)
_logger = logging.getLogger('drone_sdk')
_logger.setLevel(logging.INFO)
if not _logger.handlers:
    # Handler for stderr which goes to journald
    _stderr_handler = logging.StreamHandler(sys.stderr)
    _stderr_handler.setFormatter(logging.Formatter('%(message)s'))
    _logger.addHandler(_stderr_handler)


def _log(msg):
    """Log a message to both stdout (daemon capture) and stderr (journald)."""
    print(msg)  # Captured by daemon for response
    _logger.info(msg)  # Goes to journald via stderr

# =============================================================================
# SAFETY LAYER 2: Velocity and Altitude Limits
# All movement commands are clamped to these values to prevent dangerous flight
# =============================================================================
MAX_VELOCITY = 5.0       # m/s in any direction (forward, sideways, up/down)
MAX_ALTITUDE = 20.0      # meters AGL (above ground level)
MIN_ALTITUDE = 0.5       # meters (prevent underground/negative altitude commands)
MAX_YAW_RATE = 45.0      # degrees per second


def _clamp(value, min_val, max_val, name="value"):
    """Clamp a value to safe limits and warn if clamping occurred."""
    if value < min_val:
        print(f"SAFETY: {name}={value} clamped to minimum {min_val}")
        return min_val
    if value > max_val:
        print(f"SAFETY: {name}={value} clamped to maximum {max_val}")
        return max_val
    return value


# Global connection
_master = None
_mavlink_lock = threading.RLock()  # Lock for serial port access (pymavlink isn't thread-safe)
# Every write to the link, whoever sends it, goes out whole under this lock
# (_install_tx_lock): a stream that must not wait for _mavlink_lock - VIO to
# the FC at 30 Hz, while another thread blocks seconds in recv_match for an
# ACK under it - sends with this one alone (_mav_send_stream).
_mav_tx_lock = threading.RLock()

# Camera instance (lazy loaded)
_camera = None

# Ceiling guard state
_ceiling_guard_thread = None
_ceiling_guard_stop = threading.Event()
_ceiling_guard_holding = None  # clearance (m) while the guard is freezing altitude, else None


# =============================================================================
# Thread-safe MAVLink I/O primitives
# All MAVLink operations go through these to handle locking in ONE place
# =============================================================================

def _mav_send(send_func):
    """Thread-safe MAVLink send. Pass a function that takes the mavlink connection.
    
    Example: _mav_send(lambda m: m.mav.command_long_send(...))
    """
    with _mavlink_lock:
        m = _connect()
        return send_func(m)


def _mav_send_stream(send_func):
    """Send without waiting for _mavlink_lock, for fixed-rate streams (VIO).

    Holding _mavlink_lock means waiting behind whoever is in recv_match under
    it - up to 3 s for a command ACK - and the FC's visual odometry goes
    unhealthy after 300 ms without a message. Reading and writing a serial
    port or socket from two threads is safe; two writers interleaving bytes is
    not, and every write takes _mav_tx_lock (_install_tx_lock), so a message
    always goes out whole. pymavlink's sequence counter can repeat a number
    under this race, which costs nothing but a "lost packet" in the FC's stats.
    """
    m = _master
    if m is None:
        with _mavlink_lock:
            m = _connect()
    with _mav_tx_lock:
        return send_func(m)


def _install_tx_lock(m):
    """Make the connection's byte writes atomic under _mav_tx_lock. Wraps
    mavfile.write, not mav.send: pymavlink replaces m.mav when it switches to
    MAVLink 2 on the first v2 packet, but every send ends in m.write."""
    write = getattr(m, 'write', None)
    if write is None or getattr(write, '_coybot_tx_locked', False):
        return

    def locked_write(buf):
        with _mav_tx_lock:
            return write(buf)
    locked_write._coybot_tx_locked = True
    m.write = locked_write


def _mav_recv(msg_type, timeout=1.0):
    """Thread-safe MAVLink receive. Returns message or None if timeout."""
    with _mavlink_lock:
        m = _connect()
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = m.recv_match(
                type=msg_type,
                blocking=True,
                timeout=min(0.5, max(0.0, deadline - time.time())),
            )
            if msg is None:
                continue
            if msg_type != 'HEARTBEAT' or _is_target_heartbeat(m, msg):
                return msg
        return None


# STATUSTEXT seen by any reader, kept for _drain_statustext: they are the
# FC's own explanation of a refusal ("Mode change to GUIDED failed: requires
# position") and a type-filtered recv_match used to throw them away unseen.
_pending_statustext = collections.deque(maxlen=20)
_fc_text_history = collections.deque(maxlen=50)   # (time, text)

# The flight controller's own latest HEARTBEAT. pymavlink caches one HEARTBEAT
# per SYSTEM id, and on the quadcopter system 1 has two components sending
# them back to back: the FC (comp 1, autopilot=3) and an ADS-B receiver
# (comp 0, autopilot=8, type=27). The ADS-B one nearly always overwrote the
# FC's, so is_armed() and the mode wait saw "no autopilot heartbeat" and
# reported "Arm ACK'd but not armed" and "Mode change to GUIDED
# refused/unanswered" while the FC had armed and switched (the daemon's own
# heartbeat said armed=True in the same second). Measured on the aircraft.
_fc_heartbeat = None
# Latest reading from an UPWARD rangefinder, for the same reason: pymavlink
# keeps one DISTANCE_SENSOR per system, and the downward ones would hide it.
_upward_range = None


def _on_message(conn, msg):
    """pymavlink message hook: runs for every message any thread parses."""
    global _fc_heartbeat, _upward_range
    try:
        t = msg.get_type()
        if t == 'DISTANCE_SENSOR':
            if msg.orientation == UPWARD:
                _upward_range = msg
        elif t == 'HEARTBEAT':
            if (_px4.is_fc_autopilot(msg.autopilot)
                    and msg.get_srcSystem() == getattr(conn, 'target_system', msg.get_srcSystem())):
                _fc_heartbeat = msg
                if _pilot_watch_on:
                    _pilot_watch_heartbeat(msg)
        elif t == 'RC_CHANNELS':
            if (_pilot_watch_on and _pilot_control is None and msg.chancount
                    and msg.get_srcSystem() == getattr(conn, 'target_system', msg.get_srcSystem())):
                why = _pilot_watch.on_rc(
                    {n: getattr(msg, f'chan{n}_raw') for n in _pilot_watch.sticks}, time.time())
                if why:
                    _pilot_took_over(why, sticks=True)
        elif t == 'STATUSTEXT':
            text = getattr(msg, 'text', '') or ''
            _pending_statustext.append(msg)
            if not _fc_text_history or _fc_text_history[-1][1] != text:
                print(f"FC: {text}")
            _fc_text_history.append((time.time(), text))
    except Exception:
        pass


def _fc_said(fragment, since):
    """Did the FC send a STATUSTEXT containing `fragment` after `since`?"""
    fragment = fragment.lower()
    return any(ts >= since and fragment in text.lower() for ts, text in list(_fc_text_history))


def _drain_backlog(m, limit=2000, max_s=0.2):
    """Parse everything already waiting on the link. Caller holds the lock.

    recv_match(type=X, blocking=True) returns the OLDEST queued X, and
    pymavlink stamps a message when it parses it, not when it was sent, so a
    backlog looks fresh. A goto loop reading one position per 0.5 s against a
    4 Hz stream falls further behind every second: in ArduCopter SITL a survey
    leg reported "still 1.2 m from" a point the aircraft had been hovering on
    for 17 s (an independent MAVLink link showed it there) and was abandoned.
    Draining leaves the newest of each type in pymavlink's cache instead.
    """
    # Bounded in time as well as count: a link that never goes quiet must not
    # hold the lock (see test_is_armed_bounds_stale_heartbeat_drain).
    deadline = time.time() + max_s
    for _ in range(limit):
        if m.recv_match(blocking=False) is None or time.time() > deadline:
            return


def _mav_recv_any(timeout=0.5):
    """Thread-safe MAVLink receive any message type. Returns message or None."""
    with _mavlink_lock:
        m = _connect()
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = m.recv_match(
                blocking=True,
                timeout=min(0.5, max(0.0, deadline - time.time())),
            )
            if msg is None:
                continue
            if msg.get_type() != 'HEARTBEAT' or _is_target_heartbeat(m, msg):
                return msg
        return None


def _mav_command(command_func, ack_command_id, timeout=3):
    """Send a command and wait for ACK atomically (holding lock throughout).
    
    This prevents other threads from consuming the ACK message.
    Timeout kept short (3s default) to minimize blocking other threads.
    Returns (success: bool, result_code: int or None)
    """
    with _mavlink_lock:
        m = _connect()
        command_func(m)
        
        start = time.time()
        while time.time() - start < timeout:
            msg = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.3)
            if msg and msg.command == ack_command_id:
                return msg.result == 0, msg.result
        return False, None

def _fc_cached(msg_type, max_age=1.5):
    """Freshest `msg_type` from the AUTOPILOT's own system id, or None.

    pymavlink caches the last message of every type per source system as it
    parses, whichever thread's recv_match read it - so this sees messages
    another thread consumed, and never mistakes another MAVLink component's
    HEARTBEAT (the quadcopter has a non-autopilot one on sys 0) for the FC's.
    """
    with _mavlink_lock:
        m = _connect()
        if msg_type == 'HEARTBEAT' and _on_message in getattr(m, 'message_hooks', ()):
            msg = _fc_heartbeat
        else:
            st = getattr(m, 'sysid_state', {}).get(m.target_system)
            msg = st.messages.get(msg_type) if st is not None else None
    if msg is None or time.time() - getattr(msg, '_timestamp', 0) > max_age:
        return None
    if msg_type == 'HEARTBEAT' and not _px4.is_fc_autopilot(msg.autopilot):
        return None
    return msg


def _pump(seconds=0.2):
    """Read whatever arrives for `seconds`, filling pymavlink's caches."""
    end = time.time() + seconds
    with _mavlink_lock:
        m = _connect()
        _ensure_streams(m)
        _drain_backlog(m)
        while time.time() < end:
            if m.recv_match(blocking=True, timeout=0.05) is None:
                continue


_last_stream_request = 0.0


def _ensure_streams(m):
    """Ask for the telemetry this module reads, rather than relying on the
    daemon's heartbeat having asked for it (a mission run without the daemon
    had no position or attitude stream at all). Caller holds the lock."""
    global _last_stream_request
    if time.time() - _last_stream_request < 10.0:
        return
    for stream in (mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                   mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
                   mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS):
        m.mav.request_data_stream_send(m.target_system, m.target_component, stream, 4, 1)
    # The pilot watch reads the sticks from RC_CHANNELS: faster, so a pilot
    # grabbing the aircraft is noticed in ~0.2 s rather than ~0.5 s.
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 10, 1)
    _last_stream_request = time.time()


# S3 configuration (loaded from config)
_s3_client = None
_s3_bucket = None
_s3_credentials_expiry = None

# Config, certs, and logs live alongside this file by default (repo:
# drone/common/; on-device flat deploy: ~/drone-api/). Override with
# COYBOT_SDK_CONFIG_DIR or set_config_path() when running as an installed
# package with config living elsewhere (e.g. examples/, a customer's own
# project layout).
_script_dir = Path(__file__).parent.absolute()
DRONE_DIR = Path(os.environ.get("COYBOT_SDK_CONFIG_DIR", _script_dir)).absolute()


def set_config_path(path):
    """Override the directory where config.yaml, certs/, and logs live.

    Defaults to this file's own directory (or $COYBOT_SDK_CONFIG_DIR), which
    matches flat on-device deployment. Call this when running the SDK as an
    installed package pointed at a different config directory.
    """
    global DRONE_DIR
    DRONE_DIR = Path(path).absolute()


def _is_flight_controller_heartbeat(msg):
    """Return whether a heartbeat identifies the autopilot (ArduPilot or PX4) component."""
    return (
        msg.get_srcSystem() != 0
        and _px4.is_fc_autopilot(msg.autopilot)
        and msg.get_srcComponent()
        == getattr(mavutil.mavlink, 'MAV_COMP_ID_AUTOPILOT1', 1)
    )


def _is_target_heartbeat(conn, msg):
    return (
        msg.get_srcSystem() == conn.target_system
        and msg.get_srcComponent() == conn.target_component
    )


# Which autopilot answered (MAV_AUTOPILOT_*), set by _connect().
_autopilot = None
# What kind of vehicle it is: 'copter' | 'plane' | 'vtol' | 'rover' (px4_compat.vehicle_family),
# from its heartbeat's MAV_TYPE, set by _connect(). Picks the PX4 mode table.
_vehicle_family = None


def _is_px4():
    return _autopilot == _px4.AUTOPILOT_PX4


def vehicle_family():
    """'copter', 'plane', 'vtol' or 'rover' (the connected vehicle's kind, from its
    heartbeat), or None until the flight controller has answered."""
    return _vehicle_family


def _configured_vehicle_type():
    try:
        return _load_config().get('vehicle_type')
    except Exception:
        return None


def _family_of(msg):
    """The vehicle family of the vehicle sending this heartbeat."""
    if _vehicle_family is not None and msg.get_srcSystem() == getattr(_master, 'target_system', None):
        return _vehicle_family
    return _px4.vehicle_family(getattr(msg, 'type', None), _configured_vehicle_type())


def autopilot_name():
    """'px4', 'ardupilot', or None until the flight controller has answered."""
    if _autopilot is None:
        return None
    return 'px4' if _autopilot == _px4.AUTOPILOT_PX4 else 'ardupilot'


def _mode_string(msg):
    """The flight mode in drone_sdk's own (ArduPilot-style) vocabulary, for either autopilot."""
    if msg.autopilot == _px4.AUTOPILOT_PX4:
        return _px4.px4_mode_name(msg.custom_mode, _family_of(msg))
    table = _px4.ardupilot_mode_map(getattr(msg, 'type', None))
    if table and msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED:
        return table.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
    try:
        return mavutil.mode_string_v10(msg)
    except Exception:
        return f"MODE_{msg.custom_mode}"


def _connect():
    """Get or create MAVLink connection. Must be called with _mavlink_lock held.
    
    Raises ConnectionError if the flight controller is not detected.
    """
    global _master, _autopilot, _vehicle_family
    # Note: caller must hold _mavlink_lock (RLock allows re-entry if needed)
    if _master is None:
        import os
        import yaml

        port = '/dev/ttyACM0'
        baud = 115200
        config_path = DRONE_DIR / 'config.yaml'
        if config_path.exists():
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f) or {}
            port = config.get('serial_port', port)
            baud = config.get('baud_rate', baud)

        # Env overrides, e.g. for SITL: COYBOT_SDK_SERIAL_PORT=tcp:127.0.0.1:5760
        port = os.environ.get('COYBOT_SDK_SERIAL_PORT', port)
        baud = int(os.environ.get('COYBOT_SDK_BAUD_RATE', baud))

        # Network URLs (SITL, MAVProxy, etc.) bypass the serial-device check.
        is_network = port.startswith(('tcp:', 'tcpin:', 'udp:', 'udpin:', 'udpout:'))
        if not is_network and not os.path.exists(port):
            raise ConnectionError(
                f"Flight controller not found at {port}. "
                f"Check USB connection and verify the serial port in config.yaml. "
                f"For SITL/simulation, set COYBOT_SDK_SERIAL_PORT to a MAVLink URL "
                f"(e.g. tcp:127.0.0.1:5760)."
            )

        print(f"Connecting to {port} at {baud}...")
        if is_network:
            _master = mavutil.mavlink_connection(port, source_system=255)
        else:
            _master = mavutil.mavlink_connection(port, baud=baud, source_system=255)

        # Ignore companion/GCS heartbeats. Commanding the first nonzero source can
        # target the wrong MAVLink component and makes its armed state authoritative.
        deadline = time.time() + 10.0
        fc_heartbeat = None
        while time.time() < deadline:
            msg = _master.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0)
            if msg and _is_flight_controller_heartbeat(msg):
                fc_heartbeat = msg
                break

        if fc_heartbeat is None:
            try:
                _master.close()
            except Exception:
                pass
            _master = None
            raise ConnectionError(
                f"Flight controller not responding on {port}. "
                f"Got no ArduPilot or PX4 autopilot heartbeat within 10 seconds. "
                f"Check that the flight controller is powered on and connected."
            )
        _autopilot = fc_heartbeat.autopilot
        _vehicle_family = _px4.vehicle_family(getattr(fc_heartbeat, 'type', None), _configured_vehicle_type())
        _install_tx_lock(_master)
        _master.target_system = fc_heartbeat.get_srcSystem()
        _master.target_component = fc_heartbeat.get_srcComponent()
        hooks = getattr(_master, 'message_hooks', None)
        if hooks is not None and _on_message not in hooks:
            hooks.append(_on_message)
        print(f"Connected to {'PX4' if _autopilot == _px4.AUTOPILOT_PX4 else 'ArduPilot'} flight controller "
              f"({_vehicle_family}, MAV_TYPE {getattr(fc_heartbeat, 'type', '?')}; "
              f"system {_master.target_system}, comp {_master.target_component})")
    return _master


def disconnect():
    """Close MAVLink connection and reset state. Thread-safe."""
    global _master, _autopilot, _vehicle_family
    with _mavlink_lock:
        if _master is not None:
            try:
                # Clear pymavlink's internal message state to prevent stale data
                if hasattr(_master, 'sysid_state'):
                    _master.sysid_state.clear()
                # Close the underlying port explicitly
                if hasattr(_master, 'port') and _master.port:
                    _master.port.close()
                _master.close()
            except:
                pass
            _master = None
            _autopilot = None
            _vehicle_family = None
            print("MAVLink connection closed")


def _wait_for_ack(command_id, timeout=5):
    """Wait for command acknowledgment."""
    start = time.time()
    while time.time() - start < timeout:
        try:
            msg = _mav_recv('COMMAND_ACK', timeout=0.5)
            if msg and msg.command == command_id:
                result_names = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
                               3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS"}
                result_str = result_names.get(msg.result, f"UNKNOWN({msg.result})")
                _log(f"ACK: command={msg.command}, result={result_str}")
                return msg.result == 0
        except TypeError as e:
            _log(f"Warning: pymavlink message parse error: {e}")
            continue
    _log(f"ACK timeout for command {command_id}")
    return False


def _drain_statustext(timeout=2.0, print_msgs=True):
    """Drain recent STATUSTEXT messages for debugging.
    
    Args:
        timeout: How long to drain messages
        print_msgs: Whether to print messages (default True)
    
    Returns:
        List of captured status text messages
    """
    start = time.time()
    seen = set()
    while _pending_statustext:
        text = getattr(_pending_statustext.popleft(), "text", None)
        if text and text not in seen:
            seen.add(text)
            if print_msgs:
                print(f"STATUSTEXT: {text}")
    while time.time() - start < timeout:
        try:
            msg = _mav_recv('STATUSTEXT', timeout=0.1)
            if msg:
                text = getattr(msg, "text", None)
                if text and text not in seen:
                    seen.add(text)
                    if print_msgs:
                        print(f"STATUSTEXT: {text}")
        except Exception:
            break
    return list(seen)


def _wait_for_mode(target_mode, timeout=5, quiet=False):
    """Wait for flight mode to change to target mode.
    
    Args:
        target_mode: Target mode string (e.g., 'GUIDED', 'LAND', 'STABILIZE')
        timeout: Maximum time to wait in seconds
    
    Returns:
        True if mode change confirmed, False if timeout
    """
    start = time.time()
    last = None
    while time.time() - start < timeout:
        _pump(0.3)
        msg = _fc_cached('HEARTBEAT', max_age=1.5)
        if msg:
            try:
                current = _mode_string(msg)
                target_mode = _px4.expected_mode(msg.autopilot, target_mode, _family_of(msg))
                if current == target_mode:
                    if not quiet:
                        print(f"Mode confirmed: {current}")
                    return True
                if current != last and not quiet:
                    print(f"Mode: {current} (waiting for {target_mode})")
                last = current
            except Exception:
                pass
    if not quiet:
        print(f"Mode change to {target_mode} timed out!")
    return False


def _connect_locked():
    """Make sure the link is up (so _autopilot is known) without the caller holding the lock."""
    with _mavlink_lock:
        return _connect()


def _rel_alt_m(msg):
    """Altitude above home (m) from a GLOBAL_POSITION_INT: the frame of every
    altitude the SDK reads or commands.

    On PX4, once a takeoff has recorded it, "home" is the ground that takeoff
    began from (AMSL), not PX4's own home: PX4 v1.17 moves its home altitude by
    ~1 m mid-flight (HomePosition altitude correction), so relative_alt jumped
    and "return home at 1 m" peaked 2.1 m up in SITL. ArduPilot's home holds
    still, and its NAV_TAKEOFF / GUIDED targets use it: relative_alt as is."""
    if _flight_ground_amsl is not None and _is_px4():
        return msg.alt / 1000.0 - _flight_ground_amsl
    return msg.relative_alt / 1000.0


def _px4_amsl(rel_alt_m):
    """PX4 takes altitudes AMSL; the SDK works relative to home (_rel_alt_m).
    Before any takeoff, home is PX4's own: GLOBAL_POSITION_INT alt - relative_alt."""
    if _flight_ground_amsl is not None:
        return _flight_ground_amsl + rel_alt_m
    for _ in range(10):
        msg = _fc_cached('GLOBAL_POSITION_INT', max_age=3.0)
        if msg is not None:
            return _px4.home_amsl_m(msg) + rel_alt_m
        _pump(0.3)
    raise RuntimeError("no GLOBAL_POSITION_INT from the PX4 flight controller")


def _px4_takeoff_amsl(climb_m):
    """PX4 takeoff target (AMSL): climb_m above where the aircraft IS, not above
    home. Indoors the GPS-height estimate drifted metres away from the stored
    home, "home + 1 m" was already below it, and PX4 answered "Already higher
    than takeoff altitude" and never climbed."""
    for _ in range(10):
        msg = _fc_cached('GLOBAL_POSITION_INT', max_age=3.0)
        if msg is not None:
            return msg.alt / 1000.0 + climb_m
        _pump(0.3)
    raise RuntimeError("no GLOBAL_POSITION_INT from the PX4 flight controller")


def _ardupilot_takeoff_rel(climb_m):
    """ArduCopter takeoff target: climb_m above where the aircraft IS, in the
    above-home frame NAV_TAKEOFF uses. Home is not always under the aircraft (a
    GCS can set and lock it elsewhere): with home 1.5 m below, "1 m" was already
    reached, so ArduCopter rejected the takeoff; with home 1.9 m above, it
    climbed 2.9 m. Read after arming - arming moves an unlocked home here."""
    pos = _fresh_position(timeout=2.0)
    return (pos[2] if pos is not None else 0.0) + climb_m


def _px4_takeoff_refusal(altitude_m):
    """PX4 never takes off lower than MIS_TAKEOFF_ALT above home: asked for 1 m
    with it at 5 m, it climbs to 5 m. Refuse instead of flying higher than the
    operator asked. None when the takeoff can go ahead."""
    min_alt = _get_param('MIS_TAKEOFF_ALT')
    if min_alt is not None and altitude_m < min_alt - 0.1:
        return (f"PX4 takes off to at least MIS_TAKEOFF_ALT = {min_alt:g} m, higher than the "
                f"{altitude_m:g} m asked for. Lower MIS_TAKEOFF_ALT in QGroundControl, or ask for "
                f"{min_alt:g} m or more.")
    return None


_MAV_LANDED_STATE_ON_GROUND = 1


def _fc_says_on_ground():
    """True only when the FC's own land detector (EXTENDED_SYS_STATE, sent by
    PX4 and ArduPilot alike) says it is on the ground; None if it does not say."""
    es = _fc_cached('EXTENDED_SYS_STATE', max_age=2.0)
    if es is None:
        return None
    return es.landed_state == _MAV_LANDED_STATE_ON_GROUND


def _wait_armed(timeout=3.0):
    """True once a heartbeat SHOWS armed. One cached read 0.3 s after the ACK
    saw the pre-arm heartbeat (PX4 sends ~1 Hz on this link), reported "ACK'd
    but not armed", and the takeoff was abandoned while PX4 sat armed until
    its preflight auto-disarm."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = _fc_cached('HEARTBEAT', max_age=1.5)
        if hb is not None and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            return True
        _pump(0.2)
    return False


def _climb_reached(alt_m, start_alt_m, altitude_m):
    """Has the aircraft climbed (most of) `altitude_m` from where the takeoff began?

    Both altitudes are AMSL (GLOBAL_POSITION_INT.alt), never relative to home.
    PX4 climbs `altitude_m` above where it IS (_px4_takeoff_amsl), and home
    does not hold still: PX4 v1.17 re-publishes home with a different altitude
    mid-flight (its HomePosition altitude correction; SITL moved it 584.13 ->
    585.59 -> 584.53 -> 585.49 m in one 22 s flight), so relative_alt jumped
    ~1 m second to second and a real 1 m climb read as 0.5 m. The test
    aircraft showed the same (+1.1 m disarmed, -1.9 m mid-run)."""
    return (alt_m - start_alt_m) >= max(altitude_m - 0.5, altitude_m * 0.85)


def _check_preflight_status():
    """Check GPS and EKF status before takeoff.
    
    Returns:
        Tuple of (ok: bool, issues: list[str])
    """
    issues = []
    
    # Request extended status stream
    _mav_send(lambda m: m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 4, 1
    ))
    
    # Check GPS
    msg = _mav_recv('GPS_RAW_INT', timeout=2)
    if msg:
        fix_types = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix",
                     4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}
        fix = fix_types.get(msg.fix_type, f"Unknown({msg.fix_type})")
        print(f"GPS: {fix}, {msg.satellites_visible} satellites")
        if msg.fix_type < 3:
            issues.append(f"GPS not ready: {fix}")
    else:
        print("GPS: No data received")
        issues.append("GPS: No data received")
    
    # Check EKF. ArduCopter streams EKF_STATUS_REPORT only in EXTRA3, which
    # nothing here asks for: request the one message.
    _mav_send(lambda m: _request_message(m, 193))   # EKF_STATUS_REPORT
    msg = _mav_recv('EKF_STATUS_REPORT', timeout=1)
    if msg:
        flags = msg.flags
        ekf_status = []
        if flags & 0x01:
            ekf_status.append("attitude:OK")
        else:
            issues.append("EKF: attitude not ready")
        if flags & 0x10:
            ekf_status.append("hpos:OK")
        elif flags & 0x08:
            ekf_status.append("hpos:REL")
        else:
            issues.append("EKF: horizontal position not ready")
        if flags & 0x20:
            ekf_status.append("vpos:OK")
        print(f"EKF: flags=0x{flags:02x} ({', '.join(ekf_status) if ekf_status else 'not ready'})")
        if flags & 0x10:
            # An absolute position without a GPS fix: an EKF origin plus
            # ExternalNav (VIO) or optical flow. The GPS is not what it flies on.
            gps = [i for i in issues if i.startswith("GPS")]
            if gps:
                print("GPS: not needed - the EKF has an absolute position from another "
                      "source (EKF origin + ExternalNav / optical flow)")
                issues = [i for i in issues if i not in gps]
    else:
        print("EKF: No status received (may be OK on some FCs)")
    
    return len(issues) == 0, issues


def _wait_for_disarm(timeout=30):
    """Wait until the vehicle reports disarmed via HEARTBEAT."""
    start = time.time()
    while time.time() - start < timeout:
        try:
            msg = _mav_recv('HEARTBEAT', timeout=0.5)
            if msg:
                armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                if not armed:
                    print("Disarmed (landing complete)")
                    return True
        except Exception:
            pass
    print("Landing timeout - still armed")
    return False


def _force_arm_allowed():
    """Force-arming skips every FC pre-arm check, battery included. Off unless
    config.yaml sets allow_force_arm: true (e.g. a bench rig with no GPS)."""
    return bool(_load_config().get('allow_force_arm', False))


def _send_arm(force):
    return _mav_command(
        lambda m: m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 21196 if force else 0, 0, 0, 0, 0, 0
        ), 400)


def _arm_checked():
    """Normal arm, so the FC's pre-arm checks (battery, GPS, EKF...) apply.
    Falls back to force only when allowed. Returns (ack_ok, result)."""
    ack_ok, result = _send_arm(force=False)
    if ack_ok:
        return ack_ok, result
    reasons = _drain_statustext(timeout=1, print_msgs=False) or []
    for r in reasons:
        _log(f"  FC: {r}")
    if not _force_arm_allowed():
        _log("Arm refused by the FC's pre-arm checks (above). Not force-arming: "
             "fix the cause, or set allow_force_arm: true in config.yaml for a bench rig.")
        return ack_ok, result
    _log("WARNING: force-arming past the FC's pre-arm checks (allow_force_arm is set)")
    return _send_arm(force=True)


def arm():
    """Arm the drone motors. Returns True only if actually armed."""
    _log("Arming...")
    
    # Check if already armed
    if is_armed():
        _log("Already armed!")
        return True
    
    # Ensure DISARM_DELAY is long enough to survive waits between arm and takeoff
    # (ArduPilot parameter; PX4 has no such setting and its own auto-disarm differs).
    _connect_locked()
    if not _is_px4():
        _mav_send(lambda m: m.mav.param_set_send(
            m.target_system, m.target_component,
            b"DISARM_DELAY", 30.0, mavutil.mavlink.MAV_PARAM_TYPE_INT8))

    # An armable mode first: ArduPilot STABILIZE. PX4 refuses to arm in a
    # manual mode (Stabilized) without stick input, which an autonomous aircraft
    # does not have (PX4 v1.17 SITL: "Resolve system health failures first"):
    # it arms in Hold, the mode a PX4 takeoff starts from anyway.
    if _is_px4():
        _set_mode_confirmed('GUIDED', timeout=4)
    else:
        _mav_send(lambda m: _request_mode(m, 0, 'STABILIZE'))
        time.sleep(0.5)
    
    # Send arm command and wait for ACK atomically (prevents heartbeat thread from stealing ACK)
    ack_ok, result = _arm_checked()
    
    result_names = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
                    3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS"}
    
    if result is None:
        _log("Arm command not acknowledged - checking FC status...")
        status_msgs = _drain_statustext(timeout=1)
        if status_msgs:
            for msg in status_msgs:
                _log(f"  FC: {msg}")
        else:
            _log("  No status messages from FC")
        return False
    
    _log(f"Arm ACK: {result_names.get(result, result)}")
    
    if not ack_ok:
        _log("Arm command rejected by FC")
        return False
    
    # Wait for motors and verify armed, from a heartbeat that shows it
    _log("Waiting for motors...")
    if _wait_armed(timeout=4.0):
        _log("Armed confirmed!")
        return True
    else:
        _log("Arm ACK'd but not armed - FC may have auto-disarmed")
        status_msgs = _drain_statustext(timeout=1)
        for msg in status_msgs:
            _log(f"  FC: {msg}")
        return False


def disarm():
    """Disarm the drone motors."""
    print("Disarming...")
    _mav_send(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 0, 21196, 0, 0, 0, 0, 0  # disarm with force
    ))
    success = _wait_for_ack(400)
    if success:
        print("Disarmed!")
    else:
        print("Disarm failed!")
    return success


def safe_disarm():
    """Disarm motors — only when on the ground (relative altitude < 1 m).

    Raises RuntimeError if the drone appears airborne. Use land() first when flying.

    The FC's own land detector decides when it reports one: after a flight the
    relative altitude on the ground read ~2 m (PX4 SITL; the test aircraft drifted 1-2 m
    outdoors), this refused, and an arm test left the aircraft armed on the
    ground. Altitude is only the fallback for an FC that reports no land state.
    """
    on_ground = _fc_says_on_ground()
    if on_ground is True:
        return disarm()
    if on_ground is False:
        raise RuntimeError("safe_disarm() refused: the flight controller says it is "
                           "airborne - call land() first")
    _mav_send(lambda m: m.mav.request_data_stream_send(
        1, 1, mavutil.mavlink.MAV_DATA_STREAM_POSITION, 4, 1))
    start = time.time()
    rel_alt = None
    while time.time() - start < 3:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg:
            rel_alt = _rel_alt_m(msg)
            break
    if rel_alt is not None and rel_alt > 1.0:
        raise RuntimeError(
            f"safe_disarm() refused: drone is {rel_alt:.1f}m above ground — call land() first")
    return disarm()


POSITION_WAIT_S = 45.0


def takeoff(altitude_m):
    """Take off to specified altitude in meters. Arms automatically if needed.

    SAFETY: Altitude is clamped to MIN_ALTITUDE..MAX_ALTITUDE range.
    
    Returns:
        True if takeoff command succeeded, False otherwise
    """
    if _pilot_refuses("TAKEOFF"):
        return False
    altitude_m = _clamp(altitude_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    if is_flying():
        return _airborne_takeoff(altitude_m)
    _log(f"Taking off to {altitude_m}m...")
    
    _drain_statustext(timeout=0.5, print_msgs=False)
    
    _connect_locked()
    # Set GUIDED mode (PX4: Hold). Arming needs an armable mode on both
    # autopilots: a PX4 left in Land by the previous flight refused to arm,
    # and showed it with a red status LED.
    asked = time.time()
    _log("Setting GUIDED mode...")
    ok = _set_mode_confirmed('GUIDED')
    if not ok and _fc_said('requires position', asked):
        # GUIDED needs the EKF's position estimate, which arrives some
        # seconds after the GPS fix (15 s after boot in SITL). Waiting for it
        # is the takeoff the operator asked for; failing hands it to a
        # replan that hits the same wall.
        _log(f"FC has no position estimate yet - waiting up to {POSITION_WAIT_S:.0f}s for it")
        ok = _set_mode_confirmed('GUIDED', timeout=POSITION_WAIT_S)
    if not ok:
        _log("ERROR: Failed to enter GUIDED mode")
        _drain_statustext()
        return False
    
    # Run preflight checks
    _log("Running preflight checks...")
    batt_ok, batt_reason = _battery_preflight(altitude_m)
    if not batt_ok:
        _log(f"TAKEOFF REFUSED: {batt_reason}")
        _disarm_if_on_ground()
        return False
    ok, issues = _check_preflight_status()
    if not ok:
        for issue in issues:
            _log(f"  WARNING: {issue}")
        _log("Continuing despite warnings...")
    
    # Everything slow happens BEFORE arming: an armed aircraft that has not
    # taken off is auto-disarmed (PX4 COM_DISARM_PRFLT, 10 s; ArduPilot
    # DISARM_DELAY), and these reads took seconds.
    if _is_px4():
        refusal = _px4_takeoff_refusal(altitude_m)
        if refusal:
            _log(f"TAKEOFF REFUSED: {refusal}")
            return False
        nan = float('nan')
        # pitch (default), -, -, yaw (unchanged), lat/lon NaN = straight up from here, alt AMSL
        takeoff_params = (-1.0, 0, 0, nan, nan, nan, _px4_takeoff_amsl(altitude_m))
    else:
        takeoff_params = None   # ArduPilot: set once armed (arming moves home)
    global _flight_home, _flight_ground_amsl
    pos = _fresh_position(timeout=2.0) or _position_relative()
    _flight_home = (pos[0], pos[1]) if pos else None

    # Check if armed using fresh heartbeat (not cached state)
    if is_armed():
        _log("Already armed, skipping arm step")
    else:
        _log("Arming (normal)...")
        asked = time.time()
        ack_ok, result = _arm_checked()
        if not ack_ok and _fc_said('position estimate', asked):
            # Right after power-up the EKF has a GPS fix but no position
            # estimate yet ("PreArm: Need Position Estimate", ArduCopter SITL
            # ~20 s after boot). Nothing is armed: wait for it, as the GUIDED
            # step above already does, instead of failing the takeoff.
            _log(f"FC has no position estimate yet - waiting up to {POSITION_WAIT_S:.0f}s to arm")
            deadline = time.time() + POSITION_WAIT_S
            while not ack_ok and time.time() < deadline:
                if _pilot_control is not None or _abort_event.is_set():
                    break
                time.sleep(3.0)
                ack_ok, result = _arm_checked()
        if not ack_ok:
            _log(f"Arm failed (result={result})")
            return False

        _log("Arm ACK received, waiting for motors...")
        if not _wait_armed(timeout=3.0):
            _log("ERROR: Arm command ACK'd but drone not armed!")
            _drain_statustext()
            _disarm_if_on_ground()   # in case it arms after we gave up
            return False
        _log("Armed confirmed!")
    
    # Where the climb starts (AMSL), for the "reached" check below. Without a
    # reading it is taken from the first one in the climb loop: a climb
    # measured from 0 m AMSL would count as reached at once.
    start_amsl = _fresh_amsl(timeout=2.0)
    if _is_px4():
        _flight_ground_amsl = start_amsl   # None: PX4's own home until a takeoff records one
    if takeoff_params is None:
        takeoff_params = (0, 0, 0, 0, 0, 0, _ardupilot_takeoff_rel(altitude_m))

    # Send takeoff command atomically (PX4 wants the altitude AMSL, ArduPilot relative)
    _log(f"Sending takeoff to {altitude_m}m...")
    ack_ok, result = _mav_command(
        lambda m: m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, *takeoff_params
        ), 22)
    
    if not ack_ok:
        _log(f"Takeoff command failed! (result={result})")
        _drain_statustext()
        _disarm_if_on_ground(since_amsl=start_amsl)
        return False
    start_battery_guard()
    _start_pilot_watch()
    
    # Wait for the altitude to be REACHED, not for a timer: a climb blocked by
    # the ceiling guard (or anything else) used to report "Reached" anyway, and
    # the mission then flew its remaining phases from wherever it was stuck.
    # At least 20 s: PX4 SITL took 6.4-9.2 s from arming to 0.85 of a 1 m
    # takeoff - ~3 s spooling up on the ground, then Takeoff ends within
    # NAV_MC_ALT_RAD (0.8 m) of the target and Hold creeps the rest at ~0.1 m/s.
    # 10 s landed real climbs that were still on their way up.
    timeout = max(altitude_m * 3, 20)
    _log(f"Climbing... (up to {timeout:.0f}s)")
    climbed = None
    deadline = time.time() + timeout
    while time.time() < deadline:
        if _pilot_control is not None:
            _log("TAKEOFF STOPPED: the pilot took control")
            return False
        if _abort_event.is_set():
            _log("TAKEOFF STOPPED: the operator stopped the flight")
            hold_here()
            return False
        hb = _fc_cached('HEARTBEAT', max_age=1.5)
        if hb is not None and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            # Only a fresh heartbeat that SAYS disarmed ends it: a missing one
            # (link hiccup) must not end the mission of an aircraft in the air.
            # The altitude estimate alone is not proof of flight: indoors a
            # GPS-height EKF drifted 1.3 m on an aircraft PX4 had already
            # auto-disarmed, and this reported "Reached 1.3m".
            _log("TAKEOFF FAILED: the flight controller disarmed before the aircraft climbed")
            for text in _drain_statustext(timeout=0.5, print_msgs=False) or []:
                _log(f"  FC: {text}")
            return False
        amsl = _fresh_amsl()
        if amsl is not None:
            if start_amsl is None:
                start_amsl = amsl
            climbed = amsl - start_amsl
            # Altitude alone was fooled by drift on the ground ("Reached 0.9m"
            # with the props never spinning up); the FC's land detector must agree.
            if _climb_reached(amsl, start_amsl, altitude_m) and not _fc_says_on_ground():
                _log(f"Reached {altitude_m:g}m: climbed {climbed:.1f}m")
                return True
        time.sleep(0.5)
    why = ""
    if _ceiling_guard_holding is not None:
        why = (f" - the ceiling guard is holding altitude: the upward rangefinder reads "
               f"{_ceiling_guard_holding:.2f}m clearance")
    got = f"{climbed:.1f}m" if climbed is not None else "an unknown altitude"
    _log(f"TAKEOFF FAILED: only climbed {got} of {altitude_m}m{why}. Landing.")
    land()
    return False


def _airborne_takeoff(altitude_m):
    """A mission's first phase is always a takeoff, and a follow-up sent
    mid-flight ("hover here for 30 s") starts with one too. A real takeoff
    then would re-take "home" as this mid-air point, so the flight home went
    back here instead of to the ground, and send NAV_TAKEOFF, which the FC
    refuses in flight. Already up: keep home, hold the position, go to the
    altitude asked for."""
    pos = _fresh_position(timeout=2.0) or _position_relative()
    _log(f"Already airborne at {pos[2]:.1f}m: holding position, going to {altitude_m}m, home unchanged")
    _start_pilot_watch()
    if goto(pos[0], pos[1], altitude_m) is False:
        return False
    deadline = time.time() + max(10.0, abs(altitude_m - pos[2]) * 3)
    while time.time() < deadline:
        if _pilot_control is not None:
            return False
        if _abort_event.is_set():
            hold_here()
            return False
        p = _fresh_position()
        if p is not None and abs(p[2] - altitude_m) <= max(0.5, altitude_m * 0.1):
            return True
        time.sleep(0.5)
    _log(f"Did not reach {altitude_m}m from the air")
    return False


def land():
    """Land the drone. Sets LAND mode and lets FC handle landing and auto-disarm.
    Refused (False) while the pilot has control: they are the ones landing it."""
    if _pilot_refuses("LAND"):
        return False
    print("Landing...")
    def send_land(m):
        _request_mode(m, 'LAND')
        try:
            m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0
            )
        except Exception:
            pass
    _mav_send(send_land)
    print("LAND command sent - waiting for auto-disarm")
    if _wait_for_disarm(timeout=45):
        _leave_land_mode()


def _leave_land_mode():
    """Down and disarmed: back to GUIDED (PX4: Hold). Left in LAND, neither
    autopilot will arm again, and PX4 shows that as a red status LED."""
    try:
        if not is_armed():
            _switch_mode('GUIDED', timeout=4)
    except Exception as e:
        _log(f"Could not leave LAND mode after landing: {e}")


def _disarm_if_on_ground(since_amsl=None):
    """Undo an arm() that a refused takeoff would otherwise leave spinning.

    since_amsl: the AMSL altitude when it armed, before any takeoff was accepted.
    No climb from there and an FC not saying airborne is proof it never left.
    safe_disarm()'s above-home rule alone refused with home 1.5 m below the
    aircraft (ArduCopter sends no land state) and left it armed on the ground."""
    if not is_armed():
        return
    if since_amsl is not None and _fc_says_on_ground() is not False:
        now = _fresh_amsl()
        if now is not None and now - since_amsl < 0.5:
            disarm()
            return
    try:
        safe_disarm()
    except RuntimeError as e:
        _log(str(e))


def goto(lat, lon, alt, max_alt=MAX_ALTITUDE, yaw_deg=None, speed_mps=None):
    """Fly to GPS coordinates.

    yaw_deg: compass heading to hold on the way (0 = north, clockwise). None
    leaves it to the flight controller, which turns to face each new point.

    SAFETY: Altitude is clamped to MIN_ALTITUDE..max_alt range. max_alt
    defaults to this module's own copter-oriented MAX_ALTITUDE (20m), but
    plane_sdk.py's callers (orbit(), HardwareBackend.goto() for fixedwing)
    pass their own, much higher ceiling — confirmed live in ArduPlane SITL
    that leaving this at the copter default silently clamped a fixed-wing's
    40m orbit/cruise altitude down to 20m, right at the tree-clearance floor,
    with no error or warning surfaced beyond a "SAFETY: ... clamped" log line
    easy to miss.
    """
    if _pilot_refuses("GOTO"):
        return False
    alt = _clamp(alt, MIN_ALTITUDE, max_alt, "altitude")
    if _battery_gates_apply():
        _, _, gov = _battery_models()
        pos = _position_relative()
        if pos is not None:
            cost = gov.move_cost(_flat_dist_m(pos[0], pos[1], lat, lon), alt - pos[2])
            ok, reason = check_battery_for("goto", cost, _dist_home_m(lat, lon), alt)
            if not ok:
                _log(f"GOTO REFUSED: {reason}")
                return False
    print(f"Flying to ({lat}, {lon}) at {alt}m...")
    _send_position_target(lat, lon, alt, yaw_deg, speed_mps)


def _send_position_target(lat, lon, alt_rel_m, yaw_deg=None, speed_mps=None):
    """Command the aircraft to a point (alt relative to home): ArduPilot takes a
    GUIDED position setpoint, PX4 a DO_REPOSITION (which leaves it in Hold).

    With yaw_deg None the yaw field is marked ignored, and ArduCopter then
    turns to face the point (WP_YAW_BEHAVIOR): a 2 x 2 m survey came back with
    every photo at a different heading. Given, the aircraft holds it."""
    _connect_locked()
    yaw_rad = math.radians(yaw_deg % 360.0) if yaw_deg is not None else None
    if _is_px4():
        amsl = _px4_amsl(alt_rel_m)
        # speed_mps: PX4's DO_REPOSITION ground speed; None = its default
        # (on ArduPilot a DO_CHANGE_SPEED below sets it instead).
        if speed_mps is not None:
            yaw = math.nan if yaw_rad is None else yaw_rad
            _mav_send(lambda m: _px4.send_reposition(m, lat, lon, amsl, yaw,
                                                     speed_mps=float(speed_mps)))
        elif yaw_rad is None:
            _mav_send(lambda m: _px4.send_reposition(m, lat, lon, amsl))
        else:
            _mav_send(lambda m: _px4.send_reposition(m, lat, lon, amsl, yaw_rad))
        return
    if _vehicle_family in (_px4.FAMILY_PLANE, _px4.FAMILY_VTOL):
        # ArduPlane GUIDED reads only the altitude of a position target: a
        # plane told to goto() or orbit() somewhere stayed where it was.
        _mav_send(lambda m: _px4.send_reposition(
            m, lat, lon, alt_rel_m, frame=_px4.MAV_FRAME_GLOBAL_RELATIVE_ALT))
        return
    # Bits set = fields ignored: velocity, acceleration, yaw rate, and yaw
    # unless one was asked for (bit 10).
    mask = 0b0000101111111000 if yaw_rad is not None else 0b0000111111111000
    _mav_send(lambda m: m.mav.set_position_target_global_int_send(
        0, 1, 1,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        mask,
        int(lat * 1e7), int(lon * 1e7), alt_rel_m,
        0, 0, 0, 0, 0, 0, yaw_rad or 0.0, 0
    ))
    if speed_mps is not None:
        # After the target: ArduCopter GUIDED resets its speed to WPNAV_SPD when
        # a position target switches it into position control (pva_control_start).
        _ardupilot_speed(float(speed_mps))


_ap_speed_sent = None


def _ardupilot_speed(speed_mps):
    """ArduCopter / ArduRover GUIDED fly at WPNAV_SPD (WPNAV_SPEED before 4.7) /
    WP_SPEED; DO_CHANGE_SPEED (ground speed) overrides it until the next mode
    change (a brake is one). Sent when the asked speed changes, when the flight
    mode has changed since, and every 5 s."""
    global _ap_speed_sent
    now = time.monotonic()
    mode = None
    try:
        hb = _fc_cached('HEARTBEAT', max_age=3.0)
        mode = (hb.custom_mode if hb is not None else None)
    except Exception:
        pass
    if (_ap_speed_sent is not None and abs(_ap_speed_sent[0] - speed_mps) < 0.05
            and now - _ap_speed_sent[1] < 5.0 and mode == _ap_speed_sent[2]):
        return
    _mav_send(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
        1, speed_mps, -1, 0, 0, 0, 0))
    _ap_speed_sent = (speed_mps, now, mode)


def set_velocity(vx, vy, vz):
    """Set velocity in body frame.
    vx: forward (m/s), vy: right (m/s), vz: down (m/s)
    
    SAFETY: All velocities are clamped to ±MAX_VELOCITY.
    """
    if _pilot_refuses("VELOCITY"):
        return False
    vx = _clamp(vx, -MAX_VELOCITY, MAX_VELOCITY, "vx")
    vy = _clamp(vy, -MAX_VELOCITY, MAX_VELOCITY, "vy")
    vz = _clamp(vz, -MAX_VELOCITY, MAX_VELOCITY, "vz")
    _connect_locked()
    if _is_px4():
        print(f"Setting velocity (PX4 Offboard): vx={vx}, vy={vy}, vz={vz}")
        return px4_velocity_body(vx, vy, vz)
    print(f"Setting velocity: vx={vx}, vy={vy}, vz={vz}")
    _mav_send(lambda m: m.mav.set_position_target_local_ned_send(
        0, 1, 1,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        0b0000111111000111,
        0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0
    ))


def _rc_override(chan, pwm, hold_s=1.0):
    """ArduPilot: move one RC channel as a ground station's joystick does (pwm in
    us), or hand it back to the transmitter (pwm None). The other channels are
    left alone. The FC drops an override after RC_OVERRIDE_TIME (default 3 s)
    unless it is sent again. coybot's own pilot watch is told, so the moved
    stick is not taken for the pilot."""
    chan = int(chan)
    vals = [65535] * 8 + [0] * 10          # "ignore": 65535 on 1-8, 0 on 9-18
    if pwm is None:
        vals[chan - 1] = 0 if chan <= 8 else 65534      # "release"
    else:
        vals[chan - 1] = int(round(_clamp(pwm, 1000, 2000, "rc override")))
    _pilot_watch.own(chan, time.time() + hold_s)
    _mav_send(lambda m: m.mav.rc_channels_override_send(m.target_system, m.target_component, *vals))
    return True


def reverse(speed_mps=0.5):
    """ArduRover: drive straight backwards at speed_mps (held ~3 s; send again to
    keep going). A plain backward velocity makes ArduRover turn round and drive
    forward; a zero turn rate with it makes it back up. Returns False where this
    is not supported (PX4, or not a rover)."""
    if _pilot_refuses("VELOCITY"):
        return False
    _connect_locked()
    if _is_px4():
        return False
    speed = _clamp(abs(float(speed_mps)), 0.0, MAX_VELOCITY, "reverse speed")
    _mav_send(lambda m: m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        0b0000010111000111,            # velocity + yaw rate; position, accel, yaw ignored
        0, 0, 0, -speed, 0, 0, 0, 0, 0, 0, 0
    ))
    return True


# --------------------------------------------------------------------------- PX4 Offboard
# PX4 follows velocity setpoints only in Offboard, which it grants once a setpoint
# stream is running and leaves (failsafe) when the stream stops for COM_OF_LOSS_T.
# ArduPilot takes one GUIDED velocity target and holds it ~3 s. The streamer below
# gives PX4 the same contract: each call holds its velocity for OFFBOARD_HOLD_S,
# resent at OFFBOARD_HZ, then the vehicle is put back in Hold (GUIDED).
OFFBOARD_HOLD_S = 3.0
OFFBOARD_HZ = 10.0
_offboard_lock = threading.Lock()
_offboard_sp = None          # (vn, ve, vd, yaw_rate) local NED
_offboard_until = 0.0
_offboard_thread = None
# SET_POSITION_TARGET_LOCAL_NED type_mask: velocity + yaw rate (position,
# acceleration and yaw ignored).
_OFFBOARD_VEL_MASK = 0b0000_0101_1100_0111


def _send_local_velocity(m, vn, ve, vd, yaw_rate):
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, _OFFBOARD_VEL_MASK,
        0, 0, 0, vn, ve, vd, 0, 0, 0, 0, yaw_rate)


def _offboard_loop():
    global _offboard_thread, _offboard_sp
    period = 1.0 / OFFBOARD_HZ
    asked = 0.0
    sent = 0
    granted = False
    started = time.time()
    while True:
        with _offboard_lock:
            sp, until = _offboard_sp, _offboard_until
            now = time.time()
            if sp is None or now >= until or _pilot_control is not None:
                # Ends here, under the lock, so a call that arrives after this
                # starts a new streamer instead of feeding a dying one.
                _offboard_thread = None
                _offboard_sp = None
                break
        try:
            _mav_send(lambda m: _send_local_velocity(m, *sp))
            sent += 1
            # Nothing else may be reading the link (a script that only sleeps
            # while it flies): read it here too, or the HEARTBEAT below is stale.
            _pump(period / 2)
            hb = _fc_cached('HEARTBEAT', max_age=1.5)
            if hb is not None and _px4.px4_is_offboard(hb.custom_mode):
                granted = True
            elif hb is not None and now - asked > 1.0 and sent >= 3:
                # Granted only once setpoints are flowing: ask again until it shows.
                _pilot_watch.requested('GUIDED', now)   # Offboard shows as GUIDED
                _mav_send(_px4.send_offboard_mode)
                asked = now
        except Exception as e:
            _log(f"Offboard setpoint failed: {e}")
            with _offboard_lock:
                _offboard_thread = None
                _offboard_sp = None
            return
        time.sleep(period / 2)
    _log(f"Offboard stream over: {sent} setpoints in {time.time() - started:.1f} s, "
         f"Offboard {'granted' if granted else 'NEVER granted'}")
    # Stream over: stop and hold where it is, rather than let PX4's Offboard-loss
    # failsafe decide. Skipped if a new stream has already started.
    try:
        _pump(0.1)
        hb = _fc_cached('HEARTBEAT', max_age=1.5)
        with _offboard_lock:
            restarted = _offboard_thread is not None
        if (not restarted and _pilot_control is None and hb is not None
                and _px4.px4_is_offboard(hb.custom_mode)):
            _mav_send(lambda m: _send_local_velocity(m, 0.0, 0.0, 0.0, 0.0))
            _mav_send(lambda m: _request_mode(m, 'GUIDED'))
    except Exception as e:
        _log(f"Could not leave Offboard: {e}")


def px4_velocity_ned(vn, ve, vd, yaw_rate=0.0, hold_s=OFFBOARD_HOLD_S):
    """Fly a PX4 vehicle at a local-NED velocity (m/s; yaw_rate rad/s, clockwise)
    for hold_s seconds, through Offboard. A new call replaces the setpoint and
    restarts the clock, so a control loop calling this every tick flies
    continuously. True once the stream is running."""
    global _offboard_sp, _offboard_until, _offboard_thread
    if _pilot_refuses("VELOCITY"):
        return False
    with _offboard_lock:
        _offboard_sp = (float(vn), float(ve), float(vd), float(yaw_rate))
        _offboard_until = time.time() + float(hold_s)
        if _offboard_thread is None:
            _offboard_thread = threading.Thread(target=_offboard_loop, daemon=True,
                                                name='px4-offboard')
            _offboard_thread.start()
    return True


def px4_velocity_body(vx, vy, vz, yaw_rate=0.0, hold_s=OFFBOARD_HOLD_S):
    """As px4_velocity_ned, in the body frame at the current heading: vx forward,
    vy right, vz down (m/s). The heading is read once per call, as ArduPilot
    turns a MAV_FRAME_BODY_NED target into the earth frame when it gets it."""
    att = _fc_cached('ATTITUDE', max_age=1.0)
    if att is None:
        att = _mav_recv('ATTITUDE', timeout=1.0)
    if att is None:
        _log("VELOCITY FAILED: no heading from the flight controller to turn body into local frame")
        return False
    vn, ve = _px4.body_to_local_ned(vx, vy, float(att.yaw))
    return px4_velocity_ned(vn, ve, vz, yaw_rate, hold_s)


def set_yaw(angle_deg, relative=False):
    """Set yaw angle in degrees."""
    if _pilot_refuses("YAW"):
        return False
    print(f"Setting yaw to {angle_deg}° {'(relative)' if relative else '(absolute)'}")
    _mav_send(lambda m: m.mav.command_long_send(
        1, 1, mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
        angle_deg, 25, 1 if angle_deg >= 0 else -1, 1 if relative else 0, 0, 0, 0
    ))
    time.sleep(abs(angle_deg) / 25 + 1)


def wait(seconds):
    """Wait for specified duration."""
    print(f"Waiting {seconds}s...")
    time.sleep(seconds)


def get_position():
    """Get current GPS position. Returns (lat, lon, alt_m).

    alt_m is altitude above home (relative), matching the frame used by
    goto() — so get_position()[2] can be passed directly to goto().
    """
    _mav_send(lambda m: m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_POSITION, 4, 1))
    start = time.time()
    while time.time() - start < 3:
        msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.5)
        if msg:
            return (msg.lat / 1e7, msg.lon / 1e7, _rel_alt_m(msg))
    return (0, 0, 0)


# An upward-facing rangefinder. MAVLink's MAV_SENSOR_ORIENTATION 24 is
# PITCH_90 (up); 25 is PITCH_270 (DOWN). This used to test for 25, so the
# ceiling guard measured the ground: the quadcopter has two downward
# rangefinders (RNGFND1/2_ORIENT=25) and no upward one, and before takeoff it
# logged "CEILING GUARD: 0.39m clearance - holding altitude" and kept
# re-issuing a hold at the current altitude while takeoff tried to climb.
UPWARD = 24  # MAV_SENSOR_ROTATION_PITCH_90


def _is_upward(msg):
    return msg is not None and msg.orientation == UPWARD


def get_ceiling_distance():
    """Distance from drone to ceiling via upward-facing rangefinder, in meters.

    Returns None if no sensor reading is available (sensor absent or out of range).
    """
    start = time.time()
    while time.time() - start < 2:
        _pump(0.2)
        msg = _upward_range
        if _is_upward(msg) and time.time() - msg._timestamp < 1.0:
            if msg.current_distance < msg.max_distance:
                return msg.current_distance / 100.0  # cm → m
    return None


def _ceiling_guard_loop(min_clearance):
    """Background thread: if clearance drops below threshold, freeze altitude in place."""
    global _ceiling_guard_stop, _ceiling_guard_holding
    _log(f"Ceiling guard started (min clearance={min_clearance}m)")
    clamped = False
    started = time.time()
    said_absent = False

    while not _ceiling_guard_stop.is_set():
        try:
            with _mavlink_lock:
                conn = _connect()
                # Read the cached DISTANCE_SENSOR rather than draining the link
                # for one: a type-filtered drain threw away every other message
                # (heartbeats, mode changes) that mission code was waiting for.
                for _ in range(20):
                    if conn.recv_match(blocking=False) is None:
                        break
                st = getattr(conn, 'sysid_state', {}).get(conn.target_system)
                m = _upward_range
                dist_msg = None
                if (_is_upward(m) and time.time() - m._timestamp < 0.5
                        and m.current_distance < m.max_distance):
                    dist_msg = m

                if dist_msg is None:
                    if _upward_range is None and not said_absent and time.time() - started > 3.0:
                        _log("Ceiling guard: no upward rangefinder reporting - inactive "
                             "(downward rangefinders are not a ceiling)")
                        said_absent = True
                    clamped = False
                    _ceiling_guard_holding = None
                    # No sleep or `continue` here: both used to run INSIDE the
                    # lock, so this thread held the MAVLink lock ~100% of the
                    # time and the mission thread waited seconds per command.
                    # PX4 auto-disarmed (10 s, COM_DISARM_PRFLT) before the
                    # takeoff went out; ArduPilot hid it behind DISARM_DELAY 30.
                    clearance = None
                else:
                    clearance = dist_msg.current_distance / 100.0

                if clearance is None:
                    pass

                elif clearance < min_clearance:
                    _ceiling_guard_holding = clearance
                    if not clamped:
                        _log(f"CEILING GUARD: {clearance:.2f}m clearance — holding altitude")
                        clamped = True
                    # Read current position and re-issue it as a hold target (stops ascent)
                    pos = st.messages.get('GLOBAL_POSITION_INT') if st is not None else None
                    if pos and _pilot_control is None and _is_px4():
                        _px4.send_reposition(conn, pos.lat / 1e7, pos.lon / 1e7, pos.alt / 1000.0)
                    elif pos and _pilot_control is None:
                        conn.mav.set_position_target_global_int_send(
                            0,
                            conn.target_system, conn.target_component,
                            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                            0b0000111111111000,  # position only, ignore velocity/accel/yaw
                            pos.lat, pos.lon, pos.relative_alt / 1000.0,
                            0, 0, 0, 0, 0, 0, 0, 0
                        )
                else:
                    _ceiling_guard_holding = None
                    if clamped:
                        _log(f"CEILING GUARD: clearance restored ({clearance:.2f}m), resuming")
                        clamped = False

        except Exception as e:
            _log(f"Ceiling guard error: {e}")

        time.sleep(0.1)

    _log("Ceiling guard stopped")


def start_ceiling_guard(min_clearance=0.5):
    """Start background ceiling guard. Freezes altitude if clearance drops below min_clearance (m)."""
    global _ceiling_guard_thread, _ceiling_guard_stop
    if _ceiling_guard_thread and _ceiling_guard_thread.is_alive():
        _log("Ceiling guard already running")
        return
    _ceiling_guard_stop.clear()
    _ceiling_guard_thread = threading.Thread(
        target=_ceiling_guard_loop, args=(min_clearance,), daemon=True
    )
    _ceiling_guard_thread.start()


def stop_ceiling_guard():
    """Stop the ceiling guard thread."""
    global _ceiling_guard_stop
    _ceiling_guard_stop.set()


def get_attitude():
    """Get current attitude. Returns (roll, pitch, yaw) in degrees."""
    _mav_send(lambda m: m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 4, 1))
    start = time.time()
    while time.time() - start < 3:
        msg = _mav_recv('ATTITUDE', timeout=0.5)
        if msg:
            return (math.degrees(msg.roll), math.degrees(msg.pitch), math.degrees(msg.yaw))
    return (0, 0, 0)


# =============================================================================
# SAFETY LAYER 5: Battery - estimation, preflight gate, in-flight guard.
# The logic lives in battery.py (pure, testable); this is the FC I/O around it.
#
# The FC's own SYS_STATUS.battery_remaining is NOT used as the battery level:
# it is integrated current that resets to 100% at every FC boot and freezes
# when the current sensor reads ~0 A, which is how a flat pack read 87%.
# =============================================================================

_battery_state_lock = threading.Lock()
_battery_cfg = None
_battery_estimator = None
_battery_governor = None
_battery_guard_thread = None
_battery_guard_stop = threading.Event()
_battery_guard_trip = None   # None, or {'action': 'return_home'|'land_now', 'reason': str}
_flight_home = None          # (lat, lon) captured at takeoff/arm, for trip-home cost
_flight_ground_amsl = None   # PX4: AMSL of the ground the last takeoff began from, see _rel_alt_m()
_last_fc_seed = 0.0

# ArduPilot-specific: set the FC's remaining % (ardupilotmega.xml).
_MAV_CMD_BATTERY_RESET = 42651


def _battery_models():
    """(config, estimator, governor), built lazily from config.yaml `battery:`."""
    global _battery_cfg, _battery_estimator, _battery_governor
    with _battery_state_lock:
        if _battery_cfg is None:
            _battery_cfg = _battery.BatteryConfig.from_dict(_load_config().get('battery'))
            _battery_estimator = _battery.BatteryEstimator(_battery_cfg)
            _battery_governor = _battery.BatteryGovernor(_battery_cfg)
        return _battery_cfg, _battery_estimator, _battery_governor


def battery_config():
    """The battery config this SDK decides with - config.yaml's `battery:` plus the app's
    pack settings (set_battery_pack). The mission loop shares this object, so both price
    and gate a flight from the same pack description."""
    return _battery_models()[0]


def set_battery_pack(cells=None, capacity_mah=None):
    """Override the pack's cell count / capacity (the app's battery settings)."""
    cfg, est, _ = _battery_models()
    with _battery_state_lock:
        if cells:
            cfg.cells = int(cells)
        if capacity_mah:
            cfg.capacity_mah = float(capacity_mah)


def _battery_gates_apply():
    """Only a multirotor's flight is priced by battery.py's hover-based model."""
    vt = str(_load_config().get('vehicle_type', 'quadcopter')).lower()
    return vt in ('quadcopter', 'quad', 'copter', 'multirotor')


def _read_battery_raw(max_wait=1.5):
    """One fresh FC battery reading as a battery.BatterySample.

    Pumps the link briefly and then reads pymavlink's latest-message cache, so
    it does not hold the serial lock for seconds the way a filtered
    recv_match loop would (the in-flight guard calls this every 2 s).
    """
    with _mavlink_lock:
        m = _connect()
        _ensure_streams(m)
        start = time.time()
        while time.time() - start < max_wait:
            msg = m.recv_match(blocking=True, timeout=0.1)
            if msg is not None and msg.get_type() == 'SYS_STATUS':
                break
        cache = dict(m.messages)

    def fresh(name, age=5.0):
        msg = cache.get(name)
        if msg is None:
            return None
        ts = getattr(msg, '_timestamp', None)
        return msg if ts is None or time.time() - ts <= age else None

    sys_status = fresh('SYS_STATUS')
    batt_status = fresh('BATTERY_STATUS')
    sample = _battery.BatterySample()
    if sys_status is not None:
        sample.voltage = sys_status.voltage_battery / 1000.0 if sys_status.voltage_battery not in (-1, 65535) else 0.0
        sample.current_a = sys_status.current_battery / 100.0 if sys_status.current_battery != -1 else None
        sample.fc_remaining = sys_status.battery_remaining
    if batt_status is not None and batt_status.current_consumed != -1:
        sample.consumed_mah = float(batt_status.current_consumed)
    hb = _fc_cached('HEARTBEAT', max_age=5.0)
    sample.armed = ((hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                    if hb is not None else is_armed())
    pos = _fc_cached('GLOBAL_POSITION_INT', max_age=5.0)
    if pos is not None:
        sample.flying = sample.armed and _rel_alt_m(pos) > 1.0
    scales = {} if _is_px4() else _battery_scales()   # BATT_* are ArduPilot parameters
    if scales.get('BATT_VOLT_MULT') and sample.voltage:
        sample.volt_adc_v = sample.voltage / scales['BATT_VOLT_MULT']
    if scales.get('BATT_AMP_PERVLT') and sample.current_a is not None:
        sample.curr_adc_v = sample.current_a / scales['BATT_AMP_PERVLT'] + (scales.get('BATT_AMP_OFFSET') or 0.0)
    return sample


_battery_scale_cache = {'t': 0.0, 'values': {}}


def _battery_scales(max_age_s=300.0, retry_s=60.0):
    """The FC's battery input scales (cached): what turns a reading back into
    the raw pin voltage, so a pin pinned at the ADC rail can be recognised.

    A failed read is cached too (for retry_s): each attempt holds the MAVLink
    lock for up to ~6 s, and retrying on every battery read would stall the
    heartbeat whenever the FC does not answer parameter requests.
    """
    c = _battery_scale_cache
    age = time.time() - c['t']
    if age > (max_age_s if c['values'] else retry_s) or c['t'] == 0.0:
        c['t'] = time.time()
        try:
            values = {n: _get_param(n) for n in ('BATT_VOLT_MULT', 'BATT_AMP_PERVLT', 'BATT_AMP_OFFSET')}
            c['values'] = values if any(v is not None for v in values.values()) else {}
        except Exception:
            c['values'] = {}
    return c['values']


def get_battery():
    """Battery state. Keys: voltage (V), current (A or None), remaining (%, or -1
    when it cannot be determined), source, warnings, consumed_mah, fc_remaining,
    armed.

    `remaining` is this SDK's estimate (resting-voltage curve on the ground,
    verified current count or sag-compensated voltage in the air) - not the
    FC's own counter, which is reported separately as fc_remaining.
    """
    _, estimator, _ = _battery_models()
    sample = _read_battery_raw()
    with _battery_state_lock:
        est = estimator.update(sample)
    return {
        'voltage': sample.voltage or 0,
        'remaining': est.pct if est.pct is not None else -1,
        'current': sample.current_a,
        'consumed_mah': sample.consumed_mah,
        'fc_remaining': est.fc_remaining,
        'source': est.source,
        'warnings': est.warnings,
        'armed': sample.armed,
    }


def _position_relative():
    """(lat, lon, rel_alt_m) or None, from the latest GLOBAL_POSITION_INT."""
    try:
        with _mavlink_lock:
            msg = _connect().messages.get('GLOBAL_POSITION_INT')
        if msg is None:
            return None
        return msg.lat / 1e7, msg.lon / 1e7, _rel_alt_m(msg)
    except Exception:
        return None


def _fresh_position(timeout=1.0):
    """(lat, lon, rel_alt_m) from a NEW GLOBAL_POSITION_INT, or None.
    Unlike get_position() this never returns a (0, 0, 0) placeholder."""
    msg = _fresh_global_position(timeout)
    if msg is None:
        return None
    return msg.lat / 1e7, msg.lon / 1e7, _rel_alt_m(msg)


def _fresh_amsl(timeout=1.0):
    """Altitude above mean sea level (m) from a NEW GLOBAL_POSITION_INT, or None."""
    msg = _fresh_global_position(timeout)
    return None if msg is None else msg.alt / 1000.0


def _fresh_global_position(timeout=1.0):
    with _mavlink_lock:
        m = _connect()
        _ensure_streams(m)
        _drain_backlog(m)
    msg = _fc_cached('GLOBAL_POSITION_INT', max_age=0.4)
    if msg is None:
        with _mavlink_lock:
            m = _connect()
            msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout)
    return msg


def _offset_origin():
    """Where north/east offsets are measured from: the takeoff point."""
    global _flight_home
    if _flight_home is None:
        pos = _fresh_position(timeout=2.0)
        if pos is None:
            return None
        _flight_home = (pos[0], pos[1])
    return _flight_home


def get_local_pose():
    """(east_m, north_m, up_m, yaw_rad) relative to the takeoff point, or None.
    The Backend seam's ENU pose, straight from the flight controller - for
    flying without Nav2."""
    origin = _offset_origin()
    pos = _fresh_position()
    if origin is None or pos is None:
        return None
    north = (pos[0] - origin[0]) * 111320.0
    east = (pos[1] - origin[1]) * 111320.0 * math.cos(math.radians(origin[0]))
    att = _fc_cached('ATTITUDE', max_age=1.0)
    if att is None:
        with _mavlink_lock:
            m = _connect()
            _ensure_streams(m)
            att = m.recv_match(type='ATTITUDE', blocking=True, timeout=2.0)
    if att is None:
        # Without a heading "forward" would silently mean north; say so instead.
        return None
    return east, north, pos[2], att.yaw  # ATTITUDE.yaw: 0 = north, clockwise


# ---------------------------------------------------------------------------
# Stopping a flight in progress. The operator's "stop" used to reach nothing:
# the daemon had no abort, a second mission ran alongside the first, and every
# wait in here ran to arrival. request_abort() ends the waits below; the
# caller then decides what the aircraft does (hold_here(), land(), home).
# ---------------------------------------------------------------------------
_abort_event = threading.Event()


def request_abort():
    _abort_event.set()


def clear_abort():
    _abort_event.clear()


def abort_requested():
    return _abort_event.is_set()


# ---------------------------------------------------------------------------
# The pilot's transmitter wins. The moment the pilot moves a stick or changes
# the flight mode (see pilot_override.py), coybot stops flying: every move,
# mode change, hold, land and battery-guard action is refused until the
# aircraft lands and disarms, or the transmitter itself selects GUIDED. A
# pilot landing by hand used to fight coybot: ArduCopter ignores the sticks in
# GUIDED, and coybot's next stop/hold put a mode switch back to GUIDED.
# ---------------------------------------------------------------------------
PILOT_MODE = 'LOITER'              # what grabbing the sticks hands the pilot
PILOT_MODE_FALLBACK = 'ALT_HOLD'   # LOITER needs a position estimate
# Modes in which coybot or the FC, not the pilot, is flying. Grabbing the
# sticks in one of these switches to PILOT_MODE; in any other (LOITER,
# ALT_HOLD, STABILIZE, ...) the sticks already fly it.
_AUTOMATIC_MODES = ('GUIDED', 'GUIDED_NOGPS', 'BRAKE', 'RTL', 'SMART_RTL', 'LAND', 'AUTO')

_pilot_watch = _pilot_override.PilotWatch()
_pilot_watch_on = False    # from coybot's takeoff until the aircraft disarms
_pilot_control = None      # {'reason', 'since'} while the pilot is flying
_pilot_handover = False    # the sticks took over: still to switch to PILOT_MODE
_pilot_watch_thread = None
_pilot_watch_stop = threading.Event()


def pilot_control():
    """Why the pilot has control from the transmitter, or None if coybot has it."""
    c = _pilot_control
    return c['reason'] if c else None


def _pilot_refuses(what):
    """True, and says so, if the pilot has control and `what` must not happen."""
    if _pilot_control is None:
        return False
    _log(f"{what} REFUSED: the pilot has control from the transmitter "
         f"({_pilot_control['reason']})")
    return True


def _pilot_took_over(why, sticks):
    """Runs inside the message hook, so it only records: the watch thread acts."""
    global _pilot_control, _pilot_handover
    _pilot_control = {'reason': why, 'since': time.time()}
    _pilot_handover = sticks
    _log(f"PILOT HAS CONTROL: {why}. coybot has stopped flying the aircraft and will not "
         f"command it again until it lands, or the transmitter selects GUIDED.")


def _pilot_watch_heartbeat(msg):
    """Every FC heartbeat while the watch is on (from the message hook)."""
    global _pilot_control, _pilot_handover, _pilot_watch_on
    try:
        mode = _mode_string(msg)
    except Exception:
        return
    if not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        if _pilot_control is not None:
            _log("PILOT: landed and disarmed - coybot can fly the next mission")
        _pilot_control, _pilot_handover, _pilot_watch_on = None, False, False
        return
    now = time.time()
    if _pilot_control is None:
        why = _pilot_watch.on_mode(mode, now)
        if why:
            _pilot_took_over(why, sticks=False)
        return
    if _pilot_watch.handed_back(mode):
        _log("PILOT: the transmitter selected GUIDED - control handed back to coybot")
        _pilot_control, _pilot_handover = None, False
        _pilot_watch.rebaseline()   # the sticks now rest wherever the pilot left them
    _pilot_watch.on_mode(mode, now)


def _hand_to_pilot():
    """The pilot grabbed the sticks: put the FC in a mode they actually fly."""
    mode = get_flight_mode()
    if mode not in _AUTOMATIC_MODES:
        _log(f"PILOT: already in {mode}, which the sticks fly - leaving it")
        return
    for target in (PILOT_MODE, PILOT_MODE_FALLBACK):
        if _switch_mode(target, timeout=3):
            _log(f"PILOT: switched {mode} -> {target}; the sticks fly the aircraft")
            return
    _log(f"PILOT: the FC refused {PILOT_MODE} and {PILOT_MODE_FALLBACK} and is still in "
         f"{mode} - use the transmitter's mode switch")


def _pilot_watch_loop():
    """Keep the link read (nothing else does during a hold or a wait(), and the
    sticks are only seen when RC_CHANNELS is parsed), and do the handover."""
    global _pilot_handover
    said = None
    while _pilot_watch_on and not _pilot_watch_stop.is_set():
        pause = 0.1
        try:
            with _mavlink_lock:
                m = _connect()
                _ensure_streams(m)
                _drain_backlog(m, max_s=0.02)
            if _pilot_handover:
                _pilot_handover = False
                _hand_to_pilot()
            said = None
        except Exception as e:
            if str(e) != said:   # a lost link would otherwise say so 10 times a second
                _log(f"Pilot watch error: {e}")
                said = str(e)
            pause = 1.0
        _pilot_watch_stop.wait(pause)


def _start_pilot_watch():
    """coybot is taking command of an armed aircraft: watch the transmitter
    until it disarms. Private, like anything that could switch it off: the
    generated code gets every public name in this module."""
    global _pilot_watch_on, _pilot_watch_thread
    if _pilot_watch_on and _pilot_watch_thread and _pilot_watch_thread.is_alive():
        return
    _pilot_watch.rebaseline()
    _pilot_watch.on_mode(get_flight_mode(), time.time())
    _pilot_watch_stop.clear()
    _pilot_watch_on = True
    _pilot_watch_thread = threading.Thread(target=_pilot_watch_loop, daemon=True)
    _pilot_watch_thread.start()



def is_flying():
    """Armed and more than 1 m up: a takeoff now would be a mid-air one."""
    pos = _fresh_position(timeout=1.0) or _position_relative()
    return bool(is_armed() and pos is not None and pos[2] > 1.0)


def _ground_speed():
    _fresh_position(timeout=0.5)   # pump the link: the cached message is otherwise stale
    try:
        with _mavlink_lock:
            msg = _connect().messages.get('GLOBAL_POSITION_INT')
        return math.hypot(msg.vx, msg.vy) / 100.0 if msg is not None else None
    except Exception:
        return None


def brake(timeout_s=8.0):
    """Stop now: ArduCopter's BRAKE mode, until ground speed is under 0.3 m/s.
    A new GUIDED position target alone decelerates along the normal waypoint
    curve; in SITL a stop at cruise speed ran 15 m past the point it was told
    to hold before coming back to it. True if it stopped."""
    if not _set_mode_confirmed('BRAKE', timeout=3):
        return False
    end = time.time() + timeout_s
    while time.time() < end:
        v = _ground_speed()
        if v is not None and v < 0.3:
            return True
        time.sleep(0.1)
    return False


def hold_here(brake_first=True):
    """Stop where it is and hold position and altitude, then stay in GUIDED so
    the next mission can fly on. Deliberately not battery-gated: this is the
    stop, and refusing it would leave the aircraft flying the old command.
    Refused while the pilot has control: that would take the aircraft off them."""
    if _pilot_refuses("HOLD"):
        return False
    if brake_first:
        brake()
    if get_flight_mode() != 'GUIDED' and not _set_mode_confirmed('GUIDED'):
        _log("HOLD: could not return to GUIDED - left in its current mode")
        return get_flight_mode() in ('BRAKE', 'LOITER', 'POSHOLD')
    pos = _fresh_position(timeout=2.0) or _position_relative()
    if pos is None:
        _log("HOLD FAILED: no position from the flight controller")
        return False
    alt = max(pos[2], MIN_ALTITUDE)
    _log(f"Holding position at {alt:.1f}m")
    _send_position_target(pos[0], pos[1], alt)
    return True


def goto_offset(north_m, east_m, alt_m, tol_m=1.0, timeout_s=None, yaw_deg=None):
    """Fly to a north/east offset (m) from the takeoff point at alt_m and WAIT
    until the aircraft is actually there. Returns True only on arrival.

    Without Nav2 this is the only real way to move to an offset: the Nav2
    bridge's fallback when ROS is absent merely sleeps and reports success.
    Returns False if refused (battery), stopped by the battery guard, or not
    arrived within timeout_s (default: generous for the distance). yaw_deg: see
    goto().
    """
    origin = _offset_origin()
    start = _fresh_position(timeout=2.0)
    if origin is None or start is None:
        _log("GOTO FAILED: no position from the flight controller")
        return False
    lat = origin[0] + north_m / 111320.0
    lon = origin[1] + east_m / (111320.0 * math.cos(math.radians(origin[0])))
    dist = _flat_dist_m(start[0], start[1], lat, lon)
    if timeout_s is None:
        timeout_s = 15.0 + 3.0 * (dist + abs(alt_m - start[2])) / 2.0
    if goto(lat, lon, alt_m, yaw_deg=yaw_deg) is False:
        return False
    alt_target = _clamp(alt_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    deadline = time.time() + timeout_s
    pos = start
    while time.time() < deadline:
        if _battery_guard_trip:
            _log(f"GOTO STOPPED: {_battery_guard_trip['reason']}")
            return False
        if _pilot_control is not None:
            _log("GOTO STOPPED: the pilot took control")
            return False
        if _abort_event.is_set():
            _log("GOTO STOPPED: the operator stopped the flight")
            return False
        p = _fresh_position()
        if p is not None:
            pos = p
            if (_flat_dist_m(p[0], p[1], lat, lon) <= tol_m
                    and abs(p[2] - alt_target) <= max(1.0, tol_m)):
                _log(f"Arrived at N={north_m:.1f} E={east_m:.1f} alt={p[2]:.1f}m")
                return True
        time.sleep(0.5)
    left = _flat_dist_m(pos[0], pos[1], lat, lon)
    why = ""
    if _ceiling_guard_holding is not None:
        why = f" (ceiling guard holding: {_ceiling_guard_holding:.2f}m clearance)"
    _log(f"GOTO FAILED: still {left:.1f}m from N={north_m:.1f} E={east_m:.1f} "
         f"after {timeout_s:.0f}s{why}")
    return False


# =============================================================================
# Flying without GPS: the EKF origin and the local NED frame.
#
# With ExternalNav (vio_bridge.py) or optical flow as the EKF's source, the
# flight controller has a position but no global frame until it is given an
# origin. Once it has one (set_ekf_origin), GLOBAL_POSITION_INT, home and so
# takeoff(), goto(), return_home() all work as they do on GPS. goto_local() /
# get_local_position() work in the EKF's own local NED frame (metres from the
# origin; with EK3_SRC1_YAW = ExternalNav "north" is the VIO's x axis).
# ArduCopter's GUIDED accepts a relative-only position (Copter::position_ok:
# ekf_has_relative_position with VISO enabled), but the SITL proof
# (drone/sim/sitl_gps_denied_test.py) always sets the origin first.
# =============================================================================
_ekf_origin = None          # (lat, lon, alt_amsl_m) once the FC has confirmed it
MAV_CMD_REQUEST_MESSAGE = 512
_MSG_ID_GPS_GLOBAL_ORIGIN = 49


def _request_message(m, msg_id):
    """MAV_CMD_REQUEST_MESSAGE: have the FC send one `msg_id` now. Caller holds the lock."""
    m.mav.command_long_send(m.target_system, m.target_component, MAV_CMD_REQUEST_MESSAGE,
                            0, msg_id, 0, 0, 0, 0, 0, 0)


def _origin_from(msg):
    return msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1000.0


def get_ekf_origin(timeout=2.0):
    """(lat, lon, alt_amsl_m) of the flight controller's EKF origin, or None
    if it has none (ArduPilot answers the request only once one is set)."""
    global _ekf_origin
    deadline = time.time() + timeout
    asked = 0.0
    while time.time() < deadline:
        if time.time() - asked > 1.0:
            asked = time.time()
            _mav_send(lambda m: _request_message(m, _MSG_ID_GPS_GLOBAL_ORIGIN))
        try:
            msg = _mav_recv('GPS_GLOBAL_ORIGIN', timeout=min(0.5, max(0.05, deadline - time.time())))
        except TypeError:   # pymavlink's cache on this build (see _tolerant_add_message)
            msg = None
        if msg is None:
            msg = _fc_cached('GPS_GLOBAL_ORIGIN', max_age=max(0.0, time.time() - asked) + 0.05)
        if msg is not None:
            _ekf_origin = _origin_from(msg)
            return _ekf_origin
    return None


def set_ekf_origin(lat, lon, alt_amsl_m=0.0, timeout_s=30.0):
    """Give the EKF its origin (SET_GPS_GLOBAL_ORIGIN) so an aircraft with no
    GPS fix has a global frame. Use where the aircraft stands, before arming.

    ArduPilot drops the message silently until its EKF has initialised (a few
    seconds after boot: NavEKF3_core::setOriginLLH) and refuses a second
    origin once one is set, so this resends every second until GPS_GLOBAL_ORIGIN
    reads back. Copter then sets home there by itself while disarmed
    (Copter::update_home_from_EKF).

    alt_amsl_m: metres above mean sea level (sent as mm). Returns True once
    the FC's origin is (lat, lon); False if it never confirmed, or already
    has a different origin (from GPS or an earlier call).
    """
    global _ekf_origin
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or (lat == 0 and lon == 0):
        _log(f"EKF ORIGIN REFUSED: ({lat}, {lon}) is not a location")
        return False
    lat_e7, lon_e7, alt_mm = int(round(lat * 1e7)), int(round(lon * 1e7)), int(round(alt_amsl_m * 1000))

    def same(o):
        return abs(o[0] - lat) < 2e-7 and abs(o[1] - lon) < 2e-7

    existing = get_ekf_origin(timeout=1.5)
    if existing is not None:
        if same(existing):
            _log(f"EKF origin already ({existing[0]:.7f}, {existing[1]:.7f}, {existing[2]:.1f} m)")
            return True
        _log(f"EKF ORIGIN NOT SET: the flight controller already has one at "
             f"({existing[0]:.7f}, {existing[1]:.7f}) and will not move it (reboot to clear)")
        return False
    _log(f"Setting EKF origin to ({lat:.7f}, {lon:.7f}, {alt_amsl_m:.1f} m AMSL)...")
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        _mav_send(lambda m: m.mav.set_gps_global_origin_send(
            m.target_system, lat_e7, lon_e7, alt_mm, int(time.time() * 1e6)))
        got = get_ekf_origin(timeout=1.0)
        if got is not None:
            if same(got):
                _log("EKF origin confirmed")
                return True
            _log(f"EKF ORIGIN NOT SET: the flight controller took ({got[0]:.7f}, {got[1]:.7f}) instead")
            return False
    _log(f"EKF ORIGIN NOT CONFIRMED after {timeout_s:.0f}s - is the EKF running "
         f"(and fed by VIO/flow)?")
    return False


def _fresh_local_position(timeout=1.0):
    """A NEW LOCAL_POSITION_NED from the FC, or None (see _fresh_global_position)."""
    try:
        with _mavlink_lock:
            m = _connect()
            _ensure_streams(m)
            _drain_backlog(m)
        msg = _fc_cached('LOCAL_POSITION_NED', max_age=0.4)
        if msg is None:
            with _mavlink_lock:
                m = _connect()
                msg = m.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=timeout)
        return msg
    except TypeError:   # pymavlink's cache on this build (see _tolerant_add_message)
        return None


def get_local_position():
    """(north_m, east_m, up_m) in the EKF's local frame - metres from the EKF
    origin, up positive - or None if the FC reports no local position. Works
    with no GPS fix (ExternalNav / optical flow)."""
    msg = _fresh_local_position()
    if msg is None:
        return None
    return msg.x, msg.y, -msg.z


def goto_local(north_m, east_m, up_m, yaw_deg=None, tol_m=0.5, timeout_s=None, wait=True):
    """Fly to a point in the EKF's local frame (SET_POSITION_TARGET_LOCAL_NED,
    MAV_FRAME_LOCAL_NED): north_m / east_m from the EKF origin, up_m above it.
    Needs no GPS fix. With wait (default) returns True only on arrival -
    within tol_m horizontally and max(0.5, tol_m) vertically - and False if
    refused (battery, pilot, PX4), stopped (battery guard, pilot, operator)
    or not there within timeout_s (default: generous for the distance).

    yaw_deg: heading to hold (0 = the local frame's north, clockwise); None
    leaves it to the FC. SAFETY: up_m is clamped to MIN_ALTITUDE..MAX_ALTITUDE,
    which assumes the origin is at ground level where the aircraft flies.
    """
    if _pilot_refuses("GOTO_LOCAL"):
        return False
    _connect_locked()
    if _is_px4():
        # PX4 follows local setpoints only in Offboard, which needs a
        # continuous setpoint stream; not implemented rather than ignored.
        _log("GOTO_LOCAL not supported on PX4 (needs an Offboard setpoint stream): use goto_offset()")
        return False
    up_m = _clamp(up_m, MIN_ALTITUDE, MAX_ALTITUDE, "altitude")
    start = _fresh_local_position(timeout=2.0)
    if start is None:
        _log("GOTO_LOCAL FAILED: no local position from the flight controller "
             "(is the EKF fed by VIO / optical flow?)")
        return False
    dist = math.hypot(north_m - start.x, east_m - start.y)
    climb = up_m - (-start.z)
    if _battery_gates_apply():
        _, _, gov = _battery_models()
        dist_home = None
        if _ekf_origin is not None and _flight_home is not None:
            lat = _ekf_origin[0] + north_m / 111320.0
            lon = _ekf_origin[1] + east_m / (111320.0 * math.cos(math.radians(_ekf_origin[0])))
            dist_home = _dist_home_m(lat, lon)
        ok, reason = check_battery_for("goto", gov.move_cost(dist, climb), dist_home, up_m)
        if not ok:
            _log(f"GOTO_LOCAL REFUSED: {reason}")
            return False
    yaw_rad = math.radians(yaw_deg % 360.0) if yaw_deg is not None else None
    # Bits set = fields ignored: velocity, acceleration, yaw rate, and yaw
    # unless one was asked for (bit 10) - as _send_position_target.
    mask = 0b0000101111111000 if yaw_rad is not None else 0b0000111111111000
    print(f"Flying to local N={north_m:.1f} E={east_m:.1f} up={up_m:.1f}m...")
    _mav_send(lambda m: m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
        north_m, east_m, -up_m, 0, 0, 0, 0, 0, 0, yaw_rad or 0.0, 0))
    if not wait:
        return True
    if timeout_s is None:
        timeout_s = 15.0 + 3.0 * (dist + abs(climb)) / 2.0
    deadline = time.time() + timeout_s
    pos = (start.x, start.y, -start.z)
    while time.time() < deadline:
        if _battery_guard_trip:
            _log(f"GOTO_LOCAL STOPPED: {_battery_guard_trip['reason']}")
            return False
        if _pilot_control is not None:
            _log("GOTO_LOCAL STOPPED: the pilot took control")
            return False
        if _abort_event.is_set():
            _log("GOTO_LOCAL STOPPED: the operator stopped the flight")
            return False
        p = get_local_position()
        if p is not None:
            pos = p
            if (math.hypot(p[0] - north_m, p[1] - east_m) <= tol_m
                    and abs(p[2] - up_m) <= max(0.5, tol_m)):
                _log(f"Arrived at local N={p[0]:.2f} E={p[1]:.2f} up={p[2]:.2f}m")
                return True
        time.sleep(0.2)
    left = math.hypot(pos[0] - north_m, pos[1] - east_m)
    _log(f"GOTO_LOCAL FAILED: still {left:.1f}m from N={north_m:.1f} E={east_m:.1f} "
         f"after {timeout_s:.0f}s")
    return False


def _set_ekf_source_set(n):
    """Switch the EKF to source set n (1..3: EK3_SRCn_*) - MAV_CMD_SET_EKF_SOURCE_SET,
    the MAVLink twin of an RCx_OPTION 90 switch. True if the FC accepted.
    Private: generated mission code must not change what the EKF navigates on."""
    if n not in (1, 2, 3):
        raise ValueError("EKF source set must be 1, 2 or 3")
    ok, result = _mav_command(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component, 42007,   # MAV_CMD_SET_EKF_SOURCE_SET
        0, n, 0, 0, 0, 0, 0, 0), 42007)
    _log(f"EKF source set {n}: {'accepted' if ok else f'refused (result={result})'}")
    return ok


def _flat_dist_m(lat1, lon1, lat2, lon2):
    dn = (lat2 - lat1) * 111320.0
    de = (lon2 - lon1) * 111320.0 * math.cos(math.radians(lat1))
    return math.hypot(dn, de)


def _dist_home_m(lat, lon):
    if _flight_home is None or lat is None:
        return 0.0
    return _flat_dist_m(_flight_home[0], _flight_home[1], lat, lon)


# The fields of battery.BatteryConfig the cloud planner costs a mission with
# (the cloud planner's platform table) - the same numbers this aircraft's own governor
# flies by, so the plan and the aircraft agree on what a mission costs.
_ENERGY_MODEL_KEYS = ("hover_pct_per_min", "cruise_mult", "climb_mult", "descend_mult",
                      "cruise_speed_mps", "climb_rate_mps", "descent_rate_mps",
                      "takeoff_overhead_pct", "landing_overhead_pct",
                      "landing_reserve_pct", "min_takeoff_pct")


def energy_model():
    """This aircraft's battery cost model, for the heartbeat: the % rates for the pack
    fitted now (scaled from the one they were tuned on, see BatteryConfig.rate_scale), so
    the cloud planner prices a mission as the aircraft's own governor will."""
    cfg, _, _ = _battery_models()
    out = {k: getattr(cfg, k) for k in _ENERGY_MODEL_KEYS if hasattr(cfg, k)}
    scale = cfg.rate_scale()
    for k in ("hover_pct_per_min", "takeoff_overhead_pct", "landing_overhead_pct"):
        if k in out:
            out[k] = round(out[k] * scale, 4)
    return out


def flight_home():
    """Where this flight armed - the home it returns to - or None before the
    first arm."""
    return {"lat": _flight_home[0], "lon": _flight_home[1]} if _flight_home else None


def battery_status(planned_alt_m=5.0):
    """Everything the operator needs before and during a flight, in one dict.

    can_takeoff/takeoff_reason: the preflight verdict for `planned_alt_m`.
    in_flight: the standing must-we-go-home verdict (meaningful when armed).
    actions_left: roughly how many ~30 s flying actions remain before the
    trip home eats into the reserve.
    """
    cfg, _, gov = _battery_models()
    b = get_battery()
    pct = b['remaining'] if b['remaining'] >= 0 else None
    pos = _position_relative()
    alt = max(0.0, pos[2]) if pos else 0.0
    dist_home = _dist_home_m(pos[0], pos[1]) if pos else 0.0
    pre = gov.preflight(pct, planned_alt_m)
    flight = gov.in_flight(pct, dist_home, alt)
    return {
        **b,
        'can_takeoff': pre.ok,
        'takeoff_reason': pre.reason,
        'in_flight': flight.to_dict(),
        'actions_left': gov.actions_left(pct, dist_home, alt),
        'reserve_pct': cfg.landing_reserve_pct,
        'min_takeoff_pct': cfg.min_takeoff_pct,
        'guard': dict(_battery_guard_trip) if _battery_guard_trip else None,
    }


def _battery_preflight(altitude_m):
    """(ok, reason) for taking off to altitude_m on the current pack."""
    if not _battery_gates_apply():
        return True, ""
    _, _, gov = _battery_models()
    b = get_battery()
    for w in b['warnings']:
        _log(f"  BATTERY: {w}")
    pct = b['remaining'] if b['remaining'] >= 0 else None
    v = gov.preflight(pct, altitude_m)
    src = b['source']
    if pct is not None:
        _log(f"Battery: {pct:.0f}% ({b['voltage']:.2f} V, from {src})")
    return v.ok, v.reason


def check_battery_for(kind, cost_pct, dist_home_after_m=None, alt_after_m=None):
    """Governor check for an action about to run. Returns (ok, reason).

    Always ok on the ground and for non-multirotor vehicles. Callers that know
    where the action leaves the aircraft pass it; otherwise "here" is assumed.
    """
    if not _battery_gates_apply():
        return True, ""
    _, _, gov = _battery_models()
    b = get_battery()
    if not b['armed']:
        return True, ""
    pct = b['remaining'] if b['remaining'] >= 0 else None
    pos = _position_relative()
    if dist_home_after_m is None:
        dist_home_after_m = _dist_home_m(pos[0], pos[1]) if pos else 0.0
    if alt_after_m is None:
        alt_after_m = max(0.0, pos[2]) if pos else 0.0
    v = gov.check_action(pct, cost_pct, dist_home_after_m, alt_after_m, kind=kind)
    return v.ok, v.reason


def battery_guard_tripped():
    """None, or {'action', 'reason'} once the in-flight guard has sent the
    aircraft home or down. Mission code must stop commanding when set."""
    return dict(_battery_guard_trip) if _battery_guard_trip else None


def _battery_state_path():
    return DRONE_DIR / 'battery_state.json'


def _save_last_flight(consumed_mah):
    try:
        _battery_state_path().write_text(json.dumps({
            'last_flight_consumed_mah': consumed_mah,
            'recorded_at': time.time(),
        }))
    except Exception as e:
        _log(f"Could not record flight mAh: {e}")


def _request_mode(m, mode, name=None):
    """Every mode coybot asks for goes through here, so the pilot watch can
    tell coybot's mode changes from the transmitter's. Caller holds the lock."""
    now = time.time()
    _pilot_watch.requested(name or mode, now)
    # The name the heartbeat will show, which on PX4 is often another one (HOLD,
    # BRAKE and LOITER all show as GUIDED): without it the watch reads coybot's
    # own change as the pilot's.
    shown = _px4.expected_mode(_autopilot, mode, _vehicle_family)
    if shown != (name or mode):
        _pilot_watch.requested(shown, now)
    if _is_px4():
        if not _px4.send_set_mode(m, mode, _vehicle_family):
            _log(f"PX4 has no equivalent of mode {mode!r} on a {_vehicle_family}")
        return
    if isinstance(mode, str) and _fc_heartbeat is not None:
        # By number from the autopilot's own MAV_TYPE: pymavlink's by-name lookup
        # has no table for the VTOL types 22-25 and reads the type from whichever
        # heartbeat came last (an ADS-B receiver's, on the quadcopter).
        number = _px4.ardupilot_mode_number(getattr(_fc_heartbeat, 'type', None), mode)
        if number is not None:
            mode = number
    m.set_mode(mode)


def _set_mode_confirmed(mode, timeout=8):
    """Request `mode` until the autopilot's own heartbeat shows it. Refused
    while the pilot has control from the transmitter."""
    if _pilot_refuses(f"MODE {mode}"):
        return False
    return _switch_mode(mode, timeout, yield_to_pilot=True)


def _switch_mode(mode, timeout=8, yield_to_pilot=False):
    """Request `mode` until the autopilot's own heartbeat shows it.

    Resends every 1.5 s: a single request right after arming was observed
    (ArduCopter SITL, the drone's real mission path) to go unanswered, and the
    old one-shot wait then failed the whole takeoff.
    """
    deadline = time.time() + timeout
    attempts = 0
    while time.time() < deadline:
        if yield_to_pilot and _pilot_control is not None:
            _log(f"Mode change to {mode} abandoned: the pilot took control")
            return False
        attempts += 1
        _mav_send(lambda m: _request_mode(m, mode))
        if _wait_for_mode(mode, timeout=min(1.5, max(0.1, deadline - time.time())), quiet=True):
            print(f"Mode confirmed: {mode}" + (f" (after {attempts} requests)" if attempts > 1 else ""))
            global _ap_speed_sent
            _ap_speed_sent = None        # a mode change drops a DO_CHANGE_SPEED
            return True
    _log(f"Mode change to {mode} refused/unanswered after {attempts} requests over {timeout}s")
    for text in _drain_statustext(timeout=1.0, print_msgs=False) or []:
        _log(f"  FC: {text}")
    return False


def _battery_guard_loop(interval_s):
    """While armed: if the governor says go home / land now, make the FC do it.

    Escalates only (ok -> RTL -> LAND), never back. Needs two consecutive bad
    readings before acting so a single sag spike in a climb can't trigger it.
    RTL needs a position fix; if the FC refuses RTL it lands instead.
    """
    global _battery_guard_trip, _flight_home
    _, estimator, gov = _battery_models()
    _log("Battery guard started")
    strikes = 0
    was_armed = False
    started = time.time()
    _battery_guard_told_pilot = None
    while not _battery_guard_stop.is_set():
        try:
            b = get_battery()
            if b['armed']:
                was_armed = True
                pct = b['remaining'] if b['remaining'] >= 0 else None
                pos = _position_relative()
                if _flight_home is None and pos:
                    _flight_home = (pos[0], pos[1])
                alt = max(0.0, pos[2]) if pos else 0.0
                dist_home = _dist_home_m(pos[0], pos[1]) if pos else 0.0
                v = gov.in_flight(pct, dist_home, alt)
                strikes = strikes + 1 if not v.ok else 0
                current = (_battery_guard_trip or {}).get('action')
                rank = {'ok': 0, 'return_home': 1, 'land_now': 2}
                if strikes >= 2 and _pilot_control is not None:
                    # Not overriding the pilot: they can see the aircraft, and
                    # a forced RTL is exactly the fight they took it back from.
                    if v.reason != _battery_guard_told_pilot:
                        _log(f"BATTERY GUARD: {v.reason} - the pilot has control, not overriding them")
                        _battery_guard_told_pilot = v.reason
                elif strikes >= 2 and rank.get(v.action, 0) > rank.get(current, 0):
                    _log(f"BATTERY GUARD: {v.reason}")
                    if v.action == 'return_home' and _set_mode_confirmed('RTL'):
                        _battery_guard_trip = {'action': 'return_home', 'reason': v.reason}
                    else:
                        if v.action == 'return_home':
                            _log("BATTERY GUARD: FC refused RTL - landing here instead")
                        _set_mode_confirmed('LAND')
                        _battery_guard_trip = {'action': 'land_now', 'reason': v.reason}
            elif was_armed:
                # Landed and disarmed: record the flight's mAh for current-sensor
                # calibration, then stop - the next takeoff starts a new guard.
                if estimator.last_flight_consumed_mah is not None:
                    _save_last_flight(estimator.last_flight_consumed_mah)
                if _battery_guard_trip:
                    _log(f"Battery guard: flight ended ({_battery_guard_trip['action']}); cleared")
                _battery_guard_trip = None
                break
            elif time.time() - started > 120:
                break  # never armed (takeoff refused or failed)
        except Exception as e:
            _log(f"Battery guard error: {e}")
        _battery_guard_stop.wait(interval_s)
    _log("Battery guard stopped")


def start_battery_guard(interval_s=2.0):
    """Start the in-flight battery guard (takeoff() does this itself)."""
    global _battery_guard_thread, _battery_guard_trip
    if not _battery_gates_apply():
        return
    if _battery_guard_thread and _battery_guard_thread.is_alive():
        return
    _battery_guard_trip = None
    _battery_guard_stop.clear()
    _battery_guard_thread = threading.Thread(
        target=_battery_guard_loop, args=(interval_s,), daemon=True)
    _battery_guard_thread.start()


def stop_battery_guard():
    _battery_guard_stop.set()


def seed_fc_battery_from_voltage(min_gap_pct=5.0, min_interval_s=120.0):
    """On the ground, correct the FC's own remaining % from resting voltage.

    ArduPilot's counter restarts at 100% every boot whatever pack is fitted;
    this re-seeds it (MAV_CMD_BATTERY_RESET) so the FC's own mAh failsafes
    (BATT_LOW_MAH/BATT_CRT_MAH/BATT_ARM_MAH) start from the truth. Only acts
    disarmed, on a plausible voltage, when the FC is off by min_gap_pct.
    Returns the seeded % or None.
    """
    global _last_fc_seed
    if _is_px4() or time.time() - _last_fc_seed < min_interval_s:
        return None   # MAV_CMD_BATTERY_RESET is ArduPilot-only
    b = get_battery()
    if b['armed'] or b['source'] != 'voltage_rest' or b['fc_remaining'] is None:
        return None
    if abs(b['fc_remaining'] - b['remaining']) < min_gap_pct:
        return None
    pct = int(round(b['remaining']))
    ok, result = _mav_command(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component, _MAV_CMD_BATTERY_RESET, 0,
        1, pct, 0, 0, 0, 0, 0), _MAV_CMD_BATTERY_RESET)
    _last_fc_seed = time.time()
    if ok:
        _log(f"Seeded FC battery to {pct}% from resting voltage (FC said {b['fc_remaining']}%)")
        return pct
    return None


def _get_param(name, timeout=2.0):
    """Read one FC parameter. Returns its float value or None."""
    with _mavlink_lock:
        m = _connect()
        m.mav.param_request_read_send(m.target_system, m.target_component,
                                      name.encode('utf-8'), -1)
        start = time.time()
        while time.time() - start < timeout:
            msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
            if msg and msg.param_id.rstrip('\x00') == name:
                if _is_px4():
                    return _px4.px4_param_decode(msg.param_value, msg.param_type)
                return float(msg.param_value)
    return None


def _get_param_msg(name, timeout=2.0):
    """One FC parameter's PARAM_VALUE (value and type), or None."""
    with _mavlink_lock:
        m = _connect()
        m.mav.param_request_read_send(m.target_system, m.target_component,
                                      name.encode('utf-8'), -1)
        start = time.time()
        while time.time() - start < timeout:
            msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
            if msg and msg.param_id.rstrip('\x00') == name:
                return msg
    return None


def _set_param_px4(name, value):
    """Set a PX4 parameter with its own type (PX4 checks the type and stores ints
    bytewise). True once PX4 reports the new value; False if it has no such
    parameter or did not take the value."""
    cur = _get_param_msg(name)
    if cur is None:
        _log(f"PX4 has no parameter {name}")
        return False
    ptype = int(cur.param_type)
    wire = _px4.px4_param_encode(value, ptype)
    _mav_send(lambda m: m.mav.param_set_send(
        m.target_system, m.target_component, name.encode('utf-8'), wire, ptype))
    start = time.time()
    while time.time() - start < 2:
        msg = _mav_recv('PARAM_VALUE', timeout=0.5)
        if msg and msg.param_id.rstrip('\x00') == name:
            got = _px4.px4_param_decode(msg.param_value, msg.param_type)
            return abs(got - float(value)) <= max(1e-4, 1e-4 * abs(float(value)))
    return False


def _average_voltage(seconds=3.0):
    vs = []
    end = time.time() + seconds
    while time.time() < end:
        s = _read_battery_raw(max_wait=0.6)
        if s.voltage:
            vs.append(s.voltage)
    return sum(vs) / len(vs) if vs else 0.0


def _esc_voltage(seconds=1.5):
    """Mean pack voltage reported by ESC telemetry (BLHeli32/AM32), or None."""
    vals = []
    end = time.time() + seconds
    while time.time() < end:
        msg = _mav_recv('ESC_TELEMETRY_1_TO_4', timeout=0.3)
        if msg:
            vals.extend(v / 100.0 for v in msg.voltage if v)
    return sum(vals) / len(vals) if vals else None


def _ardupilot_only(skipped):
    """For functions that write or read ArduPilot parameters (BATT_*, FS_*, ARMING_CHECK).
    PX4 names them differently (BAT1_*, COM_*, NAV_*), so on PX4 the call is
    skipped with a log line and returns `skipped`, never a half-applied config."""
    def wrap(fn):
        import functools
        @functools.wraps(fn)
        def inner(*a, **kw):
            try:
                _connect_locked()   # learn which autopilot this is
            except ConnectionError:
                pass                # no FC: the function reports that itself
            if _is_px4():
                _log(f"{fn.__name__}: skipped - ArduPilot parameters; configure this PX4 "
                     f"aircraft in QGroundControl")
                return skipped
            return fn(*a, **kw)
        return inner
    return wrap


@_ardupilot_only(None)
def battery_diagnostics():
    """Read the FC's battery-monitor setup and say what, if anything, is wrong.

    No multimeter needed: it cross-checks the FC's voltage against the LiPo
    plausibility band and ESC telemetry (if the ESCs report voltage), reports
    the board name from the FC banner so pin numbers can be looked up, and
    flags the Pixhawk-1 pin/scale values older versions of this SDK wrote to
    every board.
    """
    cfg, _, _ = _battery_models()
    names = ['BATT_MONITOR', 'BATT_VOLT_PIN', 'BATT_CURR_PIN', 'BATT_VOLT_MULT',
             'BATT_AMP_PERVLT', 'BATT_AMP_OFFSET', 'BATT_CAPACITY', 'BATT_LOW_VOLT',
             'BATT_CRT_VOLT', 'BATT_LOW_MAH', 'BATT_CRT_MAH', 'BATT_ARM_VOLT',
             'BATT_ARM_MAH', 'BATT_FS_LOW_ACT', 'BATT_FS_CRT_ACT', 'ARMING_CHECK']
    params = {n: _get_param(n) for n in names}

    # The FC prints its board name in the banner it sends on this request.
    _drain_statustext(timeout=0.2, print_msgs=False)
    _mav_send(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, 0, 1, 0, 0, 0, 0, 0, 0))
    banner = _drain_statustext(timeout=2.0, print_msgs=False)

    b = get_battery()
    esc_v = _esc_voltage()
    findings = list(b['warnings'])
    if params['BATT_MONITOR'] == 0:
        findings.append("BATT_MONITOR=0: the FC is not monitoring the battery at all")
    elif params['BATT_MONITOR'] == 3:
        findings.append("BATT_MONITOR=3 (voltage only): the FC's own % and mAh "
                        "failsafes cannot work; this SDK estimates from voltage")
    if (params['BATT_VOLT_PIN'], params['BATT_CURR_PIN'],
            params['BATT_VOLT_MULT'], params['BATT_AMP_PERVLT']) == (2.0, 3.0, 10.1, 17.0):
        findings.append(
            "BATT_VOLT_PIN/CURR_PIN/VOLT_MULT/AMP_PERVLT are 2/3/10.1/17.0 - the "
            "Pixhawk-1 + 3DR power module values older versions of this SDK wrote "
            "to every board. Unless this is that hardware, look up the pins for the "
            "board named below and set battery.fc_pins in config.yaml")
    if esc_v and b['voltage']:
        diff = b['voltage'] - esc_v
        if abs(diff) > 0.03 * esc_v + 0.2:
            findings.append(
                f"FC battery monitor reads {b['voltage']:.2f} V but ESC telemetry reads "
                f"{esc_v:.2f} V - BATT_VOLT_MULT is off; calibrate_voltage(use_esc=True) fixes it")
    if params['ARMING_CHECK'] == 0:
        findings.append("ARMING_CHECK=0: the FC's own pre-arm checks (battery included) are off")
    return {
        'board_banner': banner,
        'params': params,
        'battery': b,
        'esc_voltage': esc_v,
        'cells': cfg.cells,
        'findings': findings,
    }


@_ardupilot_only(None)
def calibrate_voltage(reference_v=None, full_charge=False, use_esc=False):
    """Correct BATT_VOLT_MULT without a multimeter. Disarmed only.

    Pick ONE reference:
      full_charge=True  - pack has just come off a LiPo charger that
                          terminated normally: it is at 4.20 V/cell.
      use_esc=True      - the ESCs' own voltage telemetry.
      reference_v=15.9  - the pack voltage the charger's display showed.
    Refuses corrections over 15%: that's a wrong pin or cell count, not scale.
    """
    cfg, _, _ = _battery_models()
    if is_armed():
        raise RuntimeError("calibrate_voltage() needs the aircraft disarmed and resting")
    if full_charge:
        reference_v = _battery.FULL_CHARGE_CELL_V * cfg.cells
        label = f"full charge ({cfg.cells}S x {_battery.FULL_CHARGE_CELL_V} V)"
    elif use_esc:
        reference_v = _esc_voltage(seconds=3.0)
        if not reference_v:
            raise RuntimeError("ESCs report no voltage telemetry - use full_charge or reference_v")
        label = "ESC telemetry"
    elif reference_v:
        label = "supplied reference"
    else:
        raise ValueError("give reference_v, full_charge=True or use_esc=True")
    measured = _average_voltage()
    ratio = _battery.voltage_mult_correction(measured, float(reference_v))
    old = _get_param('BATT_VOLT_MULT')
    if old is None:
        raise RuntimeError("could not read BATT_VOLT_MULT from the FC")
    new = round(old * ratio, 4)
    if not _set_param('BATT_VOLT_MULT', new):
        raise RuntimeError("FC did not acknowledge BATT_VOLT_MULT")
    after = _average_voltage(seconds=2.0)
    _log(f"BATT_VOLT_MULT {old} -> {new}: FC read {measured:.2f} V, {label} "
         f"{reference_v:.2f} V, now reads {after:.2f} V")
    return {'old': old, 'new': new, 'measured_v': measured,
            'reference_v': reference_v, 'now_reads_v': after}


@_ardupilot_only(None)
def calibrate_current(charger_mah, fc_consumed_mah=None):
    """Correct BATT_AMP_PERVLT from what the charger put back after a flight.

    The standard no-meter method: fly, land, recharge, and give the mAh the
    charger reports. The FC's count for that flight is recorded automatically
    at disarm (battery_state.json); pass fc_consumed_mah to override.
    """
    if fc_consumed_mah is None:
        try:
            state = json.loads(_battery_state_path().read_text())
            fc_consumed_mah = state['last_flight_consumed_mah']
        except Exception:
            raise RuntimeError("no recorded flight mAh - fly once with the battery "
                               "guard running, or pass fc_consumed_mah")
    ratio = _battery.current_scale_correction(float(fc_consumed_mah), float(charger_mah))
    old = _get_param('BATT_AMP_PERVLT')
    if old is None:
        raise RuntimeError("could not read BATT_AMP_PERVLT from the FC")
    new = round(old * ratio, 3)
    if not _set_param('BATT_AMP_PERVLT', new):
        raise RuntimeError("FC did not acknowledge BATT_AMP_PERVLT")
    _log(f"BATT_AMP_PERVLT {old} -> {new}: FC counted {fc_consumed_mah:.0f} mAh, "
         f"charger put back {charger_mah:.0f} mAh")
    return {'old': old, 'new': new, 'fc_consumed_mah': fc_consumed_mah,
            'charger_mah': charger_mah}


def is_armed():
    """Is the FLIGHT CONTROLLER armed, from its own fresh heartbeat.

    Reads pymavlink's per-system cache, so a heartbeat another thread consumed
    still counts, and a heartbeat from any other MAVLink component (the
    quadcopter's ADS-B receiver shares system id 1) is ignored - taking
    whichever heartbeat arrived last is how "Arm ACK'd but not armed" happened.
    See _fc_heartbeat.
    """
    try:
        deadline = time.time() + 3.0
        while time.time() < deadline:
            msg = _fc_cached('HEARTBEAT', max_age=1.5)
            if msg is not None:
                return (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            _pump(0.3)
    except Exception:
        return False
    return False


def get_flight_mode():
    """Get current flight mode as string."""
    start = time.time()
    while time.time() - start < 3:
        msg = _fc_cached('HEARTBEAT', max_age=1.5)
        if msg:
            return _mode_string(msg)
        _pump(0.3)
    return "UNKNOWN"


def get_telemetry():
    """Get all telemetry in one call. Returns dict with position, attitude, battery, armed status."""
    _mav_send(lambda m: m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1))
    
    telemetry = {
        'position': None,
        'attitude': None,
        'battery': None,
        'armed': None,
        'mode': None
    }
    
    start = time.time()
    collected = set()
    
    # Collect messages for up to 2 seconds or until we have all data
    while time.time() - start < 2 and len(collected) < 4:
        msg = _mav_recv_any(timeout=0.3)
        if msg is None:
            continue
            
        msg_type = msg.get_type()
        
        if msg_type == 'GLOBAL_POSITION_INT' and 'position' not in collected:
            telemetry['position'] = {
                'latitude': msg.lat / 1e7,
                'longitude': msg.lon / 1e7,
                'altitude': msg.alt / 1000.0
            }
            telemetry['altitude_agl'] = _rel_alt_m(msg)
            collected.add('position')
        elif msg_type == 'ATTITUDE' and 'attitude' not in collected:
            telemetry['attitude'] = {
                'roll': math.degrees(msg.roll),
                'pitch': math.degrees(msg.pitch),
                'yaw': math.degrees(msg.yaw)
            }
            collected.add('attitude')
        elif msg_type == 'SYS_STATUS' and 'battery' not in collected:
            telemetry['battery'] = msg.battery_remaining
            collected.add('battery')
        elif msg_type == 'HEARTBEAT' and 'armed' not in collected:
            telemetry['armed'] = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            telemetry['mode'] = _mode_string(msg)
            collected.add('armed')
    
    return telemetry


def motor_test(motor_num=None, throttle_pct=15, duration_sec=2):
    """Test motor(s) without arming. motor_num=1-4 for one motor, None to test all sequentially."""
    if motor_num is None:
        print(f"Testing all motors sequentially at {throttle_pct}% for {duration_sec}s each...")
        for m in range(1, 5):
            motor_test(m, throttle_pct, duration_sec)
        return
    print(f"Testing motor {motor_num} at {throttle_pct}% for {duration_sec}s...")
    
    _mav_send(lambda m: m.mav.command_long_send(
        1, 1, mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, 0,
        motor_num, 0, throttle_pct, duration_sec, 1, 0, 0
    ))
    
    MAV_CMD_DO_MOTOR_TEST = 209
    MAV_RESULT_NAMES = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
                        3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED"}
    
    start = time.time()
    ack_received = False
    while time.time() - start < 3:
        msg = _mav_recv('COMMAND_ACK', timeout=0.5)
        if msg and msg.command == MAV_CMD_DO_MOTOR_TEST:
            ack_received = True
            if msg.result == 0:
                print(f"Motor {motor_num} command accepted - spinning...")
                time.sleep(duration_sec + 0.5)
                print(f"Motor {motor_num} test complete")
            else:
                result_name = MAV_RESULT_NAMES.get(msg.result, f"UNKNOWN({msg.result})")
                print(f"Motor {motor_num} test FAILED: {result_name}")
                status_msg = _mav_recv('STATUSTEXT', timeout=0.5)
                if status_msg:
                    print(f"  Reason: {status_msg.text}")
            break
    
    if not ack_received:
        print(f"Motor {motor_num} test: No ACK received")
        time.sleep(duration_sec + 1)


def _set_param(name, value):
    """Set a single MAVLink parameter. Returns True if ACK received."""
    if _is_px4():
        return _set_param_px4(name, value)
    _mav_send(lambda m: m.mav.param_set_send(
        m.target_system, m.target_component,
        name.encode('utf-8'), float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    ))
    start = time.time()
    while time.time() - start < 2:
        msg = _mav_recv('PARAM_VALUE', timeout=0.5)
        if msg and msg.param_id.rstrip('\x00') == name:
            return True
        cached = _fc_cached('PARAM_VALUE', max_age=time.time() - start + 0.05)
        if cached and cached.param_id.rstrip('\x00') == name:
            return True
    return False


@_ardupilot_only(False)
def configure_battery_monitoring(n_cells=4, capacity_mah=5000, low_voltage=3.5, critical_voltage=3.3,
                                 fc_pins=None):
    """Configure ArduPilot battery monitoring and its battery failsafes.

    Deliberately does NOT write BATT_VOLT_PIN / BATT_CURR_PIN / BATT_VOLT_MULT /
    BATT_AMP_PERVLT unless fc_pins gives them: those are properties of the
    board and power module, and the board's firmware defaults are right far
    more often than any constant here. (This used to write the Pixhawk-1 +
    3DR power-module values 2/3/10.1/17.0 to every board, which leaves most
    modern FCs reading ~0 A - and a battery % that never moves.)
    fc_pins: optional {'volt_pin', 'curr_pin', 'volt_mult', 'amp_per_volt'}.
    Scale errors are better fixed with calibrate_voltage()/calibrate_current().
    """
    cfg, _, _ = _battery_models()
    print(f"Configuring battery monitoring: {n_cells}S, {capacity_mah}mAh...")

    params = {
        'BATT_CAPACITY': capacity_mah,
        # Loaded-voltage failsafes (the FC sees voltage under load in flight).
        'BATT_LOW_VOLT': round(n_cells * low_voltage, 2),
        'BATT_CRT_VOLT': round(n_cells * critical_voltage, 2),
        # mAh failsafes: RTL with reserve+5% of the pack left, land at critical.
        # Only meaningful with a working current sensor and a seeded FC counter
        # (seed_fc_battery_from_voltage); 0 would disable them.
        'BATT_LOW_MAH': int(capacity_mah * (cfg.landing_reserve_pct + 5.0) / 100.0),
        'BATT_CRT_MAH': int(capacity_mah * cfg.critical_pct / 100.0),
        # The FC's own refusal to arm on a low pack, from resting voltage.
        'BATT_ARM_VOLT': round(n_cells * _battery.cell_voltage_for_pct(cfg.min_takeoff_pct), 2),
    }
    if (_get_param('BATT_MONITOR') or 0) == 0:
        params['BATT_MONITOR'] = 4  # analog voltage + current; needs an FC reboot
    pin_keys = {'volt_pin': 'BATT_VOLT_PIN', 'curr_pin': 'BATT_CURR_PIN',
                'volt_mult': 'BATT_VOLT_MULT', 'amp_per_volt': 'BATT_AMP_PERVLT'}
    for key, name in pin_keys.items():
        if fc_pins and fc_pins.get(key) is not None:
            params[name] = fc_pins[key]

    for name, value in params.items():
        if _set_param(name, value):
            print(f"  Set {name} = {value}")
        else:
            print(f"  Warning: No ACK for {name}")

    print("Battery monitoring configured. Reboot the flight controller if "
          "BATT_MONITOR or a pin changed.")
    return True


@_ardupilot_only(False)
def configure_failsafes():
    """SAFETY LAYER 3: Configure flight controller failsafes for autonomous operation."""
    print("=" * 50)
    print("SAFETY LAYER 3: Configuring flight controller failsafes...")
    print("=" * 50)
    
    failsafe_params = {
        'FS_GCS_ENABLE': 1,      # Land on GCS heartbeat loss
        'FS_THR_ENABLE': 3,      # Land on throttle failsafe
        'FS_THR_VALUE': 975,
        'BATT_FS_LOW_ACT': 2,    # RTL on low battery (ArduCopter: 1=Land, 2=RTL)
        'BATT_FS_CRT_ACT': 1,    # Land on critical battery
        'LAND_DISARMDELAY': 2,
        'FS_EKF_ACTION': 1,      # Land on EKF failsafe
        'FS_EKF_THRESH': 0.8,
    }
    
    for name, value in failsafe_params.items():
        if _set_param(name, value):
            print(f"  Set {name} = {value}")
        else:
            print(f"  Warning: No ACK for {name}")
    
    # Save to EEPROM
    print("Saving failsafe parameters to EEPROM...")
    _mav_send(lambda m: m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE, 0, 1, 0, 0, 0, 0, 0, 0
    ))
    time.sleep(1)
    
    print("=" * 50)
    print("Failsafes configured.")
    print("=" * 50)
    return True


def setup_drone():
    """
    Initial setup for drone - configures battery monitoring and other defaults.
    Call this once when setting up a new drone.
    """
    import yaml
    
    print("=" * 50)
    print("DRONE SETUP")
    print("=" * 50)
    
    # Load config for battery settings
    config_path = DRONE_DIR / 'config.yaml'
    if config_path.exists():
        with open(config_path, 'r') as f:
            config = yaml.safe_load(f) or {}
    else:
        config = {}
    
    # Get battery config with defaults
    battery_config = config.get('battery', {})
    n_cells = battery_config.get('cells', 4)
    capacity = battery_config.get('capacity_mah', 5000)
    low_volt = battery_config.get('low_voltage_per_cell', 3.5)
    crit_volt = battery_config.get('critical_voltage_per_cell', 3.3)
    
    # Configure battery monitoring
    configure_battery_monitoring(
        n_cells=n_cells,
        capacity_mah=capacity,
        low_voltage=low_volt,
        critical_voltage=crit_volt,
        fc_pins=battery_config.get('fc_pins'),
    )
    
    print("=" * 50)
    print("Setup complete! Reboot the flight controller.")
    print("=" * 50)


# ============================================
# Camera Functions
# ============================================

def release_camera():
    """Release the camera so other processes (like video streaming) can use it."""
    global _camera
    if _camera is not None:
        try:
            _camera.stop()
            print("Camera released")
        except Exception as e:
            print(f"Warning: Error stopping camera: {e}")
        _camera = None


def _get_camera():
    """Get or create camera instance with auto-detection."""
    global _camera
    if _camera is None:
        try:
            # Try to import auto-detecting camera module
            import sys
            sys.path.insert(0, str(DRONE_DIR))
            from camera import get_camera, list_available_cameras
            
            # List available cameras for debugging
            available = list_available_cameras()
            if available:
                print(f"Available cameras: {[c['name'] for c in available]}")
            else:
                print("No cameras detected")
                return None
            
            # Auto-detect and initialize camera
            _camera = get_camera(rgb_fps=15, enable_depth=False)
            if _camera is None:
                print("Warning: Failed to initialize any camera")
                return None
            
            _camera.start()
            print(f"Camera initialized ({_camera.CAMERA_TYPE})")
        except ImportError as e:
            print(f"Warning: Camera not available: {e}")
            return None
        except Exception as e:
            print(f"Warning: Failed to initialize camera: {e}")
            import traceback
            traceback.print_exc()
            return None
    return _camera


def _drone_identity(config=None):
    """(drone_id, iot_thing_name) for this aircraft.

    The drone ID is resolved exactly as daemon.py resolves it, via
    provisioning.get_or_create_drone_id, so photo keys carry the same identity
    as the MQTT topics. Reading config.yaml's drone_id alone found nothing on
    the quadcopter (its ID lives in /etc/drone-id): every S3 upload stopped at
    "Missing drone_id in config" and every photo key said drones/unknown/.

    The thing name is not always the drone ID. It is whatever the device
    certificate is attached to -- config.yaml's iot_thing_name when present
    ("aircraft-thing-01" there, while the drone ID is drone-0123456789ab) --
    and only falls back to the drone ID.
    """
    config = _load_config() if config is None else config
    try:
        from provisioning import get_or_create_drone_id
        drone_id = get_or_create_drone_id(config.get('drone_id'))
    except Exception:
        drone_id = config.get('drone_id')
    thing_name = config.get('iot_thing_name') or config.get('thing_name') or drone_id
    return drone_id, thing_name


def _get_iot_credentials():
    """Get temporary AWS credentials from IoT credential provider."""
    import requests
    import yaml
    from datetime import datetime, timezone
    
    config_path = DRONE_DIR / 'config.yaml'
    if not config_path.exists():
        print("Error: config.yaml not found")
        return None
    
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f) or {}
    
    _, thing_name = _drone_identity(config)
    region = config.get('region', 'us-east-2')
    role_alias = config.get('s3_role_alias', 'drone-s3-access-role-alias-dev')
    credentials_endpoint = config.get('credentials_endpoint')

    if not credentials_endpoint:
        print("Error: Missing credentials_endpoint in config")
        print("  Get it with: aws iot describe-endpoint --endpoint-type iot:CredentialProvider")
        return None
    
    # Paths to IoT certificates (try both naming conventions)
    cert_dir = DRONE_DIR / 'certs'
    
    # Try device.pem/private.key (fleet provisioning format)
    cert_path = cert_dir / 'device.pem'
    key_path = cert_dir / 'private.key'
    ca_path = cert_dir / 'root-ca.pem'
    
    # Fallback to device.cert.pem/device.private.key format
    if not cert_path.exists():
        cert_path = cert_dir / 'device.cert.pem'
    if not key_path.exists():
        key_path = cert_dir / 'device.private.key'
    if not ca_path.exists():
        ca_path = cert_dir / 'AmazonRootCA1.pem'
    
    if not all(p.exists() for p in [cert_path, key_path, ca_path]):
        print(f"Error: IoT certificates not found in {cert_dir}")
        print(f"  Looking for: {cert_path.name}, {key_path.name}, {ca_path.name}")
        return None
    
    # IoT Credential Provider endpoint
    credential_endpoint = f"https://{credentials_endpoint}/role-aliases/{role_alias}/credentials"
    
    def _request(headers):
        return requests.get(
            credential_endpoint,
            cert=(str(cert_path), str(key_path)),
            verify=str(ca_path),
            headers=headers,
            timeout=15,
        )

    try:
        response = _request({'x-amzn-iot-thingname': thing_name} if thing_name else {})
        if response.status_code == 403 and thing_name and 'thing name' in response.text.lower():
            # The header only matters to a role policy that uses
            # credentials-iot:ThingName; for one that does not, a wrong name is
            # the only way to fail. Measured on the quadcopter: the drone ID
            # got "403 Invalid thing name", no header got credentials.
            print(f"IoT credentials refused thing name {thing_name!r}; retrying without it")
            response = _request({})

        if response.status_code == 200:
            creds = response.json()['credentials']
            return {
                'access_key': creds['accessKeyId'],
                'secret_key': creds['secretAccessKey'],
                'session_token': creds['sessionToken'],
                'expiry': datetime.fromisoformat(creds['expiration'].replace('Z', '+00:00'))
            }
        else:
            print(f"Error getting IoT credentials: {response.status_code} - {response.text}")
            return None
    except Exception as e:
        print(f"Error getting IoT credentials: {e}")
        return None


def _s3_client_config():
    """Fail fast and let the outbox retry: botocore's defaults (60 s connect and
    read timeouts, several retries) held one upload for minutes when the link
    was gone."""
    try:
        from botocore.config import Config
        return Config(connect_timeout=5, read_timeout=30, retries={'max_attempts': 2})
    except ImportError:
        return None


def _get_s3():
    """Get or create S3 client with fresh credentials."""
    global _s3_client, _s3_bucket, _s3_credentials_expiry
    
    from datetime import datetime, timezone
    
    # Check if credentials are expired or will expire soon (5 min buffer)
    needs_refresh = (
        _s3_client is None or 
        _s3_credentials_expiry is None or
        datetime.now(timezone.utc) >= _s3_credentials_expiry
    )
    
    if needs_refresh:
        try:
            import boto3
            import yaml
            from datetime import timedelta
            
            # Load config for bucket name
            config_path = DRONE_DIR / 'config.yaml'
            if config_path.exists():
                with open(config_path, 'r') as f:
                    config = yaml.safe_load(f) or {}
                _s3_bucket = config.get('images_bucket', 'drone-images-dev')
                region = config.get('region', 'us-east-2')
            else:
                _s3_bucket = 'drone-images-dev'
                region = 'us-east-2'
            
            # Try to get credentials from IoT credential provider
            creds = _get_iot_credentials()
            
            if creds:
                _s3_client = boto3.client(
                    's3',
                    region_name=region,
                    aws_access_key_id=creds['access_key'],
                    aws_secret_access_key=creds['secret_key'],
                    aws_session_token=creds['session_token'],
                    config=_s3_client_config(),
                )
                # Set expiry with 5 min buffer
                _s3_credentials_expiry = creds['expiry'] - timedelta(minutes=5)
                print(f"S3 initialized with IoT credentials (bucket: {_s3_bucket}, expires: {creds['expiry']})")
            else:
                # Fallback to default credentials (EC2 role, env vars, etc.)
                _s3_client = boto3.client('s3', region_name=region, config=_s3_client_config())
                _s3_credentials_expiry = datetime.now(timezone.utc) + timedelta(hours=1)
                print(f"S3 initialized with default credentials (bucket: {_s3_bucket})")
                
        except ImportError:
            print("Warning: boto3 not available, upload disabled")
            return None, None
        except Exception as e:
            print(f"Warning: Failed to initialize S3: {e}")
            return None, None
    
    return _s3_client, _s3_bucket


def _photo_fix(max_age=1.0):
    """Where the aircraft is right now, for stamping a photo: a dict with lat,
    lon, alt_msl_m, alt_above_home_m, heading_deg (None if unknown) and
    ground_speed_mps, or None with no GPS position.

    Never returns a (0, 0) placeholder: a photo with no fix is better left
    untagged than tagged with a point in the Atlantic."""
    try:
        msg = _fc_cached('GLOBAL_POSITION_INT', max_age=max_age)
        if msg is None:
            with _mavlink_lock:
                m = _connect()
                _ensure_streams(m)
                _drain_backlog(m)
            msg = _fc_cached('GLOBAL_POSITION_INT', max_age=max_age)
        if msg is None:
            msg = _mav_recv('GLOBAL_POSITION_INT', timeout=0.8)
    except Exception:
        return None
    if msg is None or (msg.lat == 0 and msg.lon == 0):
        return None
    return {
        'lat': msg.lat / 1e7,
        'lon': msg.lon / 1e7,
        'alt_msl_m': msg.alt / 1000.0,
        'alt_above_home_m': _rel_alt_m(msg),
        'heading_deg': None if msg.hdg == 65535 else msg.hdg / 100.0,
        'ground_speed_mps': math.hypot(msg.vx, msg.vy) / 100.0,
    }


photo_fix = _photo_fix   # public name, for the mission loop's interval-photo recorder


# What the most recent capture_photo stamped, for callers that report it (the
# survey manifest). One photo at a time: the camera is single-owner anyway.
_last_photo_meta = None


def last_photo_meta():
    """Metadata of the most recent capture_photo: {'when': unix time, 'fix': the
    _photo_fix dict or None}, or None before any photo."""
    return _last_photo_meta


def capture_photo(save_path=None, upload=True):
    """
    Capture a photo from the drone camera and optionally upload to S3.
    
    Args:
        save_path: Optional path to save the image. If None, uses temp file.
        upload: If True, upload to S3 and return URL. If False, return local path.
    
    Returns:
        S3 URL if uploaded, local path otherwise, or None if capture failed.
    """
    camera = _get_camera()
    if camera is None:
        print("Error: Camera not available")
        return None
    
    try:
        import cv2
        
        # Discard first few frames to let auto-exposure settle
        # Note: RealSense already does 30-frame warmup in start(), so this is minimal
        print("Warming up camera...")
        for i in range(3):
            camera.get_frame(timeout_ms=500)
        print("Camera ready")
        
        frame = camera.get_frame(timeout_ms=2000)
        grabbed_at = time.time()
        if frame is None or frame.rgb is None:
            print("Error: Failed to capture frame")
            return None
        
        if save_path is None:
            save_path = tempfile.mktemp(suffix='.jpg', prefix='drone_capture_')
        
        # Convert RGB to BGR for OpenCV
        bgr_frame = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
        cv2.imwrite(save_path, bgr_frame, [cv2.IMWRITE_JPEG_QUALITY, 85])

        # Stamp when and where, using the position read at the instant of the
        # grab. A stamping failure must cost the tags, never the photo.
        global _last_photo_meta
        fix = _photo_fix()
        _last_photo_meta = {'when': grabbed_at, 'fix': fix}
        try:
            import photo_meta
            photo_meta.stamp_jpeg_file(
                save_path, grabbed_at,
                lat=fix['lat'] if fix else None,
                lon=fix['lon'] if fix else None,
                alt_msl_m=fix['alt_msl_m'] if fix else None,
                heading_deg=fix['heading_deg'] if fix else None,
                description=(f"alt {fix['alt_above_home_m']:.1f} m above home" if fix else None),
            )
        except Exception as e:
            print(f"Warning: photo taken but not stamped with time/position: {e}")

        print(f"Photo captured: {save_path}")
        
        # Release camera after capture so video streaming can use it
        release_camera()
        
        # Upload to S3 if requested
        if upload:
            import uuid
            conversation_id = globals().get('CONVERSATION_ID') or os.environ.get('CONVERSATION_ID')
            if not conversation_id:
                conversation_id = f"photos/{uuid.uuid4().hex[:8]}"
            
            url = upload_photo(save_path, conversation_id)
            if url:
                # Printed for the codegen path, which scrapes URLs from stdout.
                # "saved": with the outbox it may still be on its way up.
                print(f"Photo saved: {url}")
                # Clean up local file
                try:
                    os.remove(save_path)
                except:
                    pass
                return url
        
        return save_path
        
    except Exception as e:
        print(f"Error capturing photo: {e}")
        # Release camera even on error
        release_camera()
        return None


def look_around(directions=4):
    """
    Rotate to N evenly-spaced headings and capture a photo at each.

    Returns a list of S3 URLs (or local paths if upload fails).
    Rotates relative to current heading so it always completes a full 360°.
    """
    urls = []
    angle_step = 360.0 / directions
    for i in range(directions):
        if i > 0:
            set_yaw(angle_step, relative=True)
            wait(1.5)  # stabilise after rotation
        url = capture_photo(upload=True)
        if url:
            urls.append(url)
    return urls


def _load_config():
    import yaml
    config_path = DRONE_DIR / 'config.yaml'
    if config_path.exists():
        with open(config_path, 'r') as f:
            return yaml.safe_load(f) or {}
    return {}


# Extension -> Content-Type. Kept explicit rather than using mimetypes so the
# set of things this SDK will upload is visible and reviewable in one place.
_CONTENT_TYPES = {
    '.jpg': 'image/jpeg',
    '.jpeg': 'image/jpeg',
    '.png': 'image/png',
    '.mp4': 'video/mp4',
    '.csv': 'text/csv',
}


def _content_type_for(filename):
    return _CONTENT_TYPES.get(Path(filename).suffix.lower(), 'application/octet-stream')


def _media_key(conversation_id, filename):
    """Build the S3 key for a media object.

    This layout is a contract, not an implementation detail: the cloud's
    upload_url_handler builds the identical key, and generate_presigned_url
    parses it back into bucket+key by string splitting. Change it in one place
    only and the app silently gets dead links.
    """
    drone_id = _drone_identity()[0] or 'unknown'
    from datetime import datetime
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    return f'drones/{drone_id}/conversations/{conversation_id}/{timestamp}_{filename}'


def upload_photo(local_path, conversation_id):
    """
    Upload a photo and return its public URL - to S3 (control_plane: aws,
    default) or to a local Ground Control Station's HTTP API
    (control_plane: gcs, see docs/control-plane.md in the eco repo).

    Thin wrapper over upload_media. Kept with this exact name and signature
    because it is named in the cloud planner's system prompts and therefore
    appears verbatim in LLM-generated code.

    Args:
        local_path: Path to the local image file.
        conversation_id: Conversation ID for organizing uploads.

    Returns:
        Public URL of the image (see upload_media: it may still be on its way),
        or None if it could not even be queued.
    """
    return upload_media(local_path, conversation_id)


# ---------------------------------------------------------------------------
# Outbox: uploads and reply messages are queued on disk and sent by a
# background worker (outbox.py), so the thread flying a mission never waits on
# the network and nothing is lost out of WiFi range. `outbox: false` in
# config.yaml restores the old inline, single-attempt upload.
# ---------------------------------------------------------------------------

_outbox = None
_outbox_lock = threading.Lock()


def outbox():
    """The process's outbox (started on first use), or None if disabled or the
    directory cannot be created - callers then upload inline as before."""
    global _outbox
    if _outbox is not None:
        return _outbox
    with _outbox_lock:
        if _outbox is not None:
            return _outbox
        config = _load_config()
        if config.get('outbox', True) is False or os.environ.get('COYBOT_OUTBOX') == 'off':
            return None
        # ~/drone-api/spool/ on the aircraft: beside config.yaml, not in /tmp,
        # so a reboot does not lose what is waiting to go.
        directory = Path(os.environ.get('COYBOT_OUTBOX_DIR') or config.get('outbox_dir')
                         or (DRONE_DIR / 'spool'))
        try:
            import outbox as _outbox_mod
            box = _outbox_mod.Outbox(directory, uploader=_upload_now, log=_logger.warning)
        except Exception as e:
            print(f"Warning: outbox unavailable ({e}); uploading inline")
            return None
        box.start()
        left = len(box.pending())
        if left:
            print(f"Outbox: {left} item(s) from before are waiting to be sent")
        _outbox = box
        return _outbox


def queue_message(topic, payload, qos=1):
    """Queue an MQTT message (a chat reply) to be published, in order after any
    media queued before it, once the daemon's link is up. False if there is no
    outbox - the caller should publish directly."""
    box = outbox()
    if box is None:
        return False
    return box.enqueue_message(topic, payload if isinstance(payload, str) else json.dumps(payload), qos)


def _media_url(key, config=None):
    """The URL an object at `key` has (or will have, once the outbox sends it).
    Known without the network, so a photo's URL can go into the survey manifest
    and the reply before the photo itself has left the aircraft."""
    config = config if config is not None else _load_config()
    if config.get('control_plane') == 'gcs':
        base = ((config.get('gcs') or {}).get('images_base_url') or '').rstrip('/')
        return f"{base}/images/{key}" if base else None
    bucket = config.get('images_bucket', 'drone-images-dev')
    return f'https://{bucket}.s3.amazonaws.com/{key}'


def _upload_now(local_path, key, content_type):
    """Send one queued object. Raises outbox.PermanentError when the server
    refuses it for a reason a retry will not fix; any other exception means
    "try again later" (no route, timeout, expired credentials, 5xx)."""
    import outbox as _outbox_mod
    config = _load_config()
    if config.get('control_plane') == 'gcs':
        gcs = config.get('gcs', {}) or {}
        base, token = gcs.get('images_base_url'), gcs.get('auth_token')
        if not base or not token:
            raise _outbox_mod.PermanentError('gcs.images_base_url / gcs.auth_token not configured')
        import urllib.request
        import urllib.error
        with open(local_path, 'rb') as f:
            data = f.read()
        req = urllib.request.Request(f"{base.rstrip('/')}/images/{key}", data=data, method='PUT')
        req.add_header('Content-Type', content_type)
        req.add_header('Authorization', f'Bearer {token}')
        try:
            with urllib.request.urlopen(req, timeout=20) as resp:
                if resp.status != 200:
                    raise RuntimeError(f"HTTP {resp.status}")
        except urllib.error.HTTPError as e:
            if 400 <= e.code < 500 and e.code not in (408, 429):
                raise _outbox_mod.PermanentError(f"HTTP {e.code}")
            raise
        _logger.info(f"Media uploaded: {key.rsplit('/', 1)[-1]}")
        return

    global _s3_client
    s3, bucket = _get_s3()
    if s3 is None or bucket is None:
        raise RuntimeError('S3 not available (no credentials yet)')
    try:
        s3.upload_file(local_path, bucket, key, ExtraArgs={'ContentType': content_type})
    except Exception as e:
        code = ''
        try:
            code = e.response['Error']['Code']
        except Exception:
            pass
        if code in ('ExpiredToken', 'InvalidAccessKeyId', 'SignatureDoesNotMatch',
                    'RequestTimeTooSkewed', 'InvalidToken'):
            _s3_client = None          # fetch fresh IoT credentials on the retry
            raise
        if code in ('AccessDenied', 'NoSuchBucket', 'InvalidBucketName'):
            raise _outbox_mod.PermanentError(code)
        raise
    _logger.info(f"Media uploaded: {key.rsplit('/', 1)[-1]}")


def upload_media(local_path, conversation_id, content_type=None):
    """Queue any media file (photo, video, manifest) for upload and return the
    URL it will have.

    The file is copied into the outbox, so the caller may delete it straight
    away. The upload itself happens in the background, retried until the link
    is back - out of WiFi range the photo is kept on the aircraft, not lost,
    and the mission is never held up waiting for it. With the outbox disabled
    (`outbox: false`) this uploads inline, once, as it used to."""
    config = _load_config()
    filename = Path(local_path).name
    key = _media_key(conversation_id, filename)
    content_type = content_type or _content_type_for(filename)

    box = outbox()
    if box is not None:
        url = _media_url(key, config)
        if url and box.enqueue_file(str(local_path), key, content_type, url):
            return url
        if not url:
            print("Error: gcs.images_base_url not configured for control_plane: gcs")
            return None
        # Could not queue (disk full): one inline attempt is all that is left.

    if config.get('control_plane') == 'gcs':
        return _upload_media_gcs(local_path, key, config.get('gcs', {}) or {}, content_type)
    return _upload_media_s3(local_path, key, content_type)


def upload_video_bytes(mp4_bytes, conversation_id, label='clip'):
    """Upload in-memory MP4 bytes and return the public URL.

    Bytes rather than a path because video_record.encode_mp4() returns bytes -
    writing them to a temp file just to read them back would add a failure mode
    (and the cleanup that capture_photo has to do) for nothing. Mirrors
    sim/cloud_creds.upload_mp4_to_s3 on the hardware path.
    """
    if not mp4_bytes:
        return None
    config = _load_config()
    key = _media_key(conversation_id, f'{label}.mp4')

    box = outbox()
    if box is not None:
        url = _media_url(key, config)
        if url and box.enqueue_bytes(bytes(mp4_bytes), key, 'video/mp4', url):
            return url

    if config.get('control_plane') == 'gcs':
        return _upload_bytes_gcs(mp4_bytes, key, config.get('gcs', {}) or {}, 'video/mp4')

    s3, bucket = _get_s3()
    if s3 is None or bucket is None:
        print("Error: S3 not available")
        return None
    try:
        s3.put_object(Bucket=bucket, Key=key, Body=mp4_bytes, ContentType='video/mp4')
        url = f'https://{bucket}.s3.amazonaws.com/{key}'
        print(f"Video uploaded: {url} ({len(mp4_bytes)} bytes)")
        return url
    except Exception as e:
        print(f"Error uploading video: {e}")
        return None


def _upload_media_s3(local_path, s3_key, content_type='image/jpeg'):
    s3, bucket = _get_s3()
    if s3 is None or bucket is None:
        print("Error: S3 not available")
        return None

    try:
        s3.upload_file(
            local_path,
            bucket,
            s3_key,
            ExtraArgs={'ContentType': content_type}
        )

        # Generate public URL
        url = f'https://{bucket}.s3.amazonaws.com/{s3_key}'
        print(f"Photo uploaded: {url}")

        return url

    except Exception as e:
        print(f"Error uploading photo: {e}")
        return None


def _upload_media_gcs(local_path, image_key, gcs_config, content_type='image/jpeg'):
    """HTTP PUT to the GCS's own /images/{key} route,
    authenticated with this drone's own pairing token - the GCS-mode
    counterpart of _upload_media_s3's IoT-role-credentialed S3 upload."""
    try:
        with open(local_path, 'rb') as f:
            return _upload_bytes_gcs(f.read(), image_key, gcs_config, content_type)
    except Exception as e:
        print(f"Error reading {local_path} for GCS upload: {e}")
        return None


def _upload_bytes_gcs(data, image_key, gcs_config, content_type):
    images_base_url = gcs_config.get('images_base_url')
    auth_token = gcs_config.get('auth_token')
    if not images_base_url or not auth_token:
        print("Error: gcs.images_base_url / gcs.auth_token not configured for control_plane: gcs")
        return None

    import urllib.request

    url = f"{images_base_url.rstrip('/')}/images/{image_key}"
    try:
        req = urllib.request.Request(url, data=data, method='PUT')
        req.add_header('Content-Type', content_type)
        req.add_header('Authorization', f'Bearer {auth_token}')
        with urllib.request.urlopen(req, timeout=30) as resp:
            if resp.status != 200:
                print(f"Error uploading media to GCS: HTTP {resp.status}")
                return None
        print(f"Media uploaded: {url}")
        return url
    except Exception as e:
        print(f"Error uploading media to GCS: {e}")
        return None


# ---------------------------------------------------------------------------
# Recording — capture that runs while the vehicle moves.
#
# These live here, not in LLM-generated code, because daemon.execute_code's
# deny-list blocks file writes (\bopen\s*\([^)]*['"][wa]) and subprocess use.
# Anything that touches the disk has to be an SDK verb.
#
# One recorder per process: the camera is a single exclusive device, so a
# second concurrent recording is a bug in the caller, not a use case.
# ---------------------------------------------------------------------------
_recorder = None


def _sdk_frame_source():
    """Frame source for the SDK's own recordings: the SDK camera directly.

    The mission loop passes backends.Backend.capture_frame instead, which
    prefers PerceptionService. This path is for the codegen route, which has no
    backend object.
    """
    camera = _get_camera()
    if camera is None:
        return None
    return camera.get_frame(timeout_ms=500)


def start_recording(mode="video", fps=6.0, interval_s=3.0, max_seconds=120.0):
    """Start recording in the background and return immediately.

    Flight commands issued after this run while the recording continues. Call
    stop_recording() to finish and upload. mode is "video" (one MP4) or
    "photos" (a still every interval_s).

    Returns True if recording started, False if one was already running.
    """
    global _recorder
    if _recorder is not None and _recorder.is_recording:
        print("Warning: already recording; ignoring start_recording()")
        return False
    # In the air a recording is paid for in hover time; on the ground it's free.
    if _battery_gates_apply():
        _, _, gov = _battery_models()
        ok, reason = check_battery_for("start_recording", gov.hover_cost(max_seconds))
        if not ok:
            _log(f"RECORDING REFUSED: {reason}")
            return False
    from media_recorder import MediaRecorder

    _recorder = MediaRecorder(
        _sdk_frame_source,
        mode=mode,
        fps=fps,
        interval_s=interval_s,
        max_seconds=max_seconds,
    )
    _recorder.start()
    return True


def stop_recording(conversation_id=None):
    """Stop the recording, encode, upload, and return the list of URLs.

    Safe to call when nothing is recording (returns []), because the mission
    loop's cleanup path calls it unconditionally.
    """
    global _recorder
    if _recorder is None:
        return []
    recorder = _recorder
    _recorder = None

    artifacts = recorder.stop()
    # Hand the camera back so the WebRTC producer can reclaim it, exactly as
    # capture_photo does after a single still.
    release_camera()
    if not artifacts:
        if recorder.error:
            print(f"Recording produced nothing: {recorder.error}")
        return []

    if conversation_id is None:
        conversation_id = globals().get('CONVERSATION_ID') or os.environ.get('CONVERSATION_ID')
    if not conversation_id:
        import uuid
        conversation_id = f"recordings/{uuid.uuid4().hex[:8]}"

    urls = []
    for artifact in artifacts:
        if isinstance(artifact, (bytes, bytearray)):
            url = upload_video_bytes(bytes(artifact), conversation_id)
        else:
            url = upload_media(str(artifact), conversation_id)
            try:
                os.remove(str(artifact))
            except OSError:
                pass
        if url:
            urls.append(url)
    return urls


def record_video(seconds=10.0, fps=6.0):
    """Record a fixed-length clip here and now, upload it, return the URL.

    The blocking one-shot form, for "take a 5 second video" with no flying in
    between. Mirrors sim_sdk.record_video. Use start_recording/stop_recording
    when the capture has to overlap a flight.
    """
    if not start_recording(mode="video", fps=fps, max_seconds=seconds):
        return None
    wait(seconds)
    urls = stop_recording()
    return urls[0] if urls else None


def return_home(alt_m=None):
    """Fly back over the takeoff point and WAIT until there. True on arrival.

    goto() only sends the setpoint and returns at once, so the obvious
    "goto(home_lat, home_lon, 5); land()" lands wherever the aircraft has got
    to by then: in ArduCopter SITL, 6.5 m from home after a survey.
    """
    if alt_m is None:
        pos = _fresh_position(timeout=2.0)
        alt_m = max(pos[2], MIN_ALTITUDE) if pos else 5.0
    # goto_offset's 1 m arrival is too loose for the spot it lands on: a survey
    # that ends on the cell beside home finishes 0.7 m out, "arrived" at once,
    # and landed there (ArduCopter SITL). Settle to HOME_TOL_M; if that does not
    # happen in time (wind), within the old 1 m still counts.
    if goto_offset(0.0, 0.0, float(alt_m), tol_m=HOME_TOL_M):
        return True
    if _battery_guard_trip or _pilot_control is not None or _abort_event.is_set():
        return False
    origin, pos = _offset_origin(), _fresh_position(timeout=2.0)
    if origin is None or pos is None:
        return False
    left = _flat_dist_m(pos[0], pos[1], origin[0], origin[1])
    if left <= 1.0:
        _log(f"Home: settled {left:.1f} m from the takeoff point, not {HOME_TOL_M} m; landing here")
        return True
    return False


HOME_TOL_M = 0.3   # how close return_home() gets to the takeoff point before it counts


SURVEY_STILL_MPS = 0.25   # ground speed under which a survey shot is sharp and really in its cell


def survey_rect(forward_m, right_m, origin_forward_m=0.0, origin_right_m=0.0,
                spacing_m=1.0, altitude_m=None, settle_s=0.5):
    """Photograph an area: one photo over the centre of every spacing_m x
    spacing_m cell of a rectangle, by the shortest route through them that
    ends back toward home, every photo facing the heading at the call so the
    photos line up.

    The rectangle is in the drone's own frame at the moment of the call:
    forward_m straight ahead, right_m to its right, the near corner
    origin_forward_m ahead and origin_right_m to the right of where it is now.
    A 5 x 5 m area at spacing_m=1 is 25 photos. Capped at 100 photos (the
    spacing is widened to fit, and said). Returns the list of photo URLs;
    stops early and returns what it has if a leg is refused.

    The aircraft must already be flying: this is a flight pattern, not a way to
    take off. On the ground it refuses and says so, rather than "surveying" a
    patch of grass from 0 m (what generated code did when it left out takeoff()).
    Each photo is stamped with time/GPS/heading by capture_photo, and a
    survey_manifest CSV (one row per photo) is uploaded beside them.
    """
    import search_patterns
    import photo_meta
    pose = get_local_pose()
    if pose is None:
        print("SURVEY FAILED: no position/heading from the flight controller")
        return []
    east0, north0, up0, yaw = pose
    if not is_armed() or up0 < 0.5:
        print("SURVEY REFUSED: the aircraft is not flying. Take off first - arm(), "
              "takeoff(altitude_m) - then survey, then return_home() and land().")
        return []
    alt = float(altitude_m) if altitude_m is not None else up0
    rel, used = search_patterns.capped_photo_grid(
        (float(forward_m), float(right_m)), (float(origin_forward_m), float(origin_right_m)),
        float(spacing_m or 1.0), heading_deg=math.degrees(yaw))
    if used > float(spacing_m or 1.0) + 1e-6:
        print(f"Survey: a photo every {spacing_m} m would be over "
              f"{search_patterns.MAX_SURVEY_PHOTOS} photos; taking one every {used:.1f} m")
    print(f"Survey: {len(rel)} photos, one per {used:g} m cell")
    # Relative to here: start at (0, 0), and home - where return_home() goes
    # next - at minus the current offset.
    order = search_patterns.plan_route(rel, start=(0.0, 0.0), end=(-east0, -north0))
    heading_deg = math.degrees(yaw)
    urls, missed, rows = [], 0, []
    for i, cell in enumerate(order):
        e, n = rel[cell]
        if not goto_offset(north0 + n, east0 + e, alt, yaw_deg=heading_deg):
            print(f"Survey stopped at photo {i + 1}/{len(rel)}: leg refused or not reached")
            break
        # goto_offset reports arrival at 1 m, a whole cell of a 1 m survey: wait
        # until it is really over the cell centre AND nearly stopped (a pass
        # through the cell at 0.9 m/s put 5 of 50 photos on a cell boundary),
        # or give up and shoot.
        time.sleep(settle_s)
        deadline = time.time() + 6.0
        prev = None
        while time.time() < deadline:
            p = get_local_pose()
            if p is None:
                break
            now = time.time()
            near = math.hypot(p[1] - (north0 + n), p[0] - (east0 + e)) <= 0.35 * used
            if prev is not None and near and now > prev[0]:
                if math.hypot(p[0] - prev[1], p[1] - prev[2]) / (now - prev[0]) <= SURVEY_STILL_MPS:
                    break
            prev = (now, p[0], p[1])
            time.sleep(0.2)
        url = capture_photo(upload=True)
        if url and str(url).startswith(("http://", "https://", "s3://")):
            urls.append(url)
            # The cell's centre in the start frame (forward/right of where the survey began).
            fwd = n * math.cos(yaw) + e * math.sin(yaw)
            rgt = e * math.cos(yaw) - n * math.sin(yaw)
            rows.append(photo_meta.survey_row(len(rows) + 1, url, cell + 1, fwd, rgt,
                                              last_photo_meta(), time.time()))
        else:
            missed += 1
    if missed:
        print(f"Survey: {missed} of {len(rel)} photos were not taken or not uploaded")
    _upload_survey_manifest(rows)
    return urls


def _upload_survey_manifest(rows):
    """Upload the survey's manifest CSV beside its photos. Never raises."""
    if not rows:
        return
    import tempfile
    import photo_meta
    ungeo = sum(1 for r in rows if r['gps'] == 'no')
    if ungeo:
        print(f"Survey: {ungeo} of {len(rows)} photos have no GPS position (no fix when they were taken), only a time")
    path = None
    try:
        with tempfile.NamedTemporaryFile('w', suffix='.csv', prefix='survey_manifest_', delete=False) as f:
            f.write(photo_meta.manifest_csv(rows))
            path = f.name
        conversation_id = globals().get('CONVERSATION_ID') or os.environ.get('CONVERSATION_ID')
        if not conversation_id:
            import uuid
            conversation_id = f"photos/{uuid.uuid4().hex[:8]}"
        url = upload_media(path, conversation_id)
        print(f"Survey manifest saved: {len(rows)} photos" if url
              else "Survey: the position/time manifest could not be saved for upload (positions are still in each photo's EXIF)")
    except Exception as e:
        print(f"Survey: manifest not uploaded: {e}")
    finally:
        if path:
            try:
                os.remove(path)
            except OSError:
                pass


def is_recording():
    """True while a recording started by start_recording() is still running."""
    return _recorder is not None and _recorder.is_recording
