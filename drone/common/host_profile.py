"""What vehicle is coybot installed on? Detect it, so coybot can configure itself.

One coybot install runs on a multicopter, rover, fixed-wing or VTOL, on ArduPilot or
PX4, with whatever sensors that airframe carries. Instead of each feature assuming a
vehicle (a 20 m copter ceiling, cameras pointing down, a 4S pack), features read a
HostProfile built here:

  flight controller  autopilot, firmware, vehicle kind, frame; speed, climb and bank
                     limits (a plane's turn radius follows); battery; from MAVLink
  sensors            rangefinders and proximity sensors the flight controller reports
                     (live DISTANCE_SENSOR / OBSTACLE_DISTANCE, and its parameters);
                     depth cameras, cameras, lidars, radars and ADS-B receivers plugged
                     into the companion (USB ids and /dev/*/by-id names)
  compute, maps      the companion board; obstacle / building / terrain files on disk

Every value carries where it came from ("detected: ...", "config", "default"), so a
wrong guess can be traced and overridden. config.yaml's `host:` section only fills
what cannot be detected (a camera's mounting direction, a lidar on Ethernet) or
overrides a detection.

Detection is split from I/O: detect() takes small adapters (a parameter reader, a
message reader, file-system listings), so it runs in tests and on any machine.
"""
from __future__ import annotations

import glob
import math
import os
import re
import subprocess
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

G = 9.81

# Body-frame direction names -> (azimuth deg, CCW from forward; elevation deg, up +).
DIRECTIONS = {
    "forward": (0.0, 0.0), "back": (180.0, 0.0), "left": (90.0, 0.0), "right": (-90.0, 0.0),
    "up": (0.0, 90.0), "down": (0.0, -90.0),
}
# MAV_SENSOR_ORIENTATION -> body direction (az, el). Yaw rotations are clockwise.
_MAV_ORIENT = {k: (-45.0 * k, 0.0) for k in range(8)}
_MAV_ORIENT.update({24: (0.0, 90.0), 25: (0.0, -90.0)})


@dataclass
class Fact:
    value: object
    source: str = "default"

    def __bool__(self):
        return self.value is not None


@dataclass
class Sensor:
    """One obstacle- or scene-sensing device, in the vehicle's body frame."""
    kind: str                 # depth_camera | camera | lidar_2d | lidar_3d | radar |
                              # rangefinder | proximity | optical_flow | adsb
    name: str
    az_deg: Optional[float] = None    # pointing: CCW from forward; None = unknown
    el_deg: Optional[float] = None    # up +
    hfov_deg: float = 0.0             # 360 for an all-round lidar / proximity ring
    vfov_deg: float = 0.0
    min_range_m: float = 0.0
    max_range_m: float = 0.0
    source: str = "default"
    has_imu: bool = False
    note: str = ""

    @property
    def sees_obstacles(self) -> bool:
        return self.kind in ("depth_camera", "lidar_2d", "lidar_3d", "radar",
                             "rangefinder", "proximity") and self.max_range_m > 0

    def direction_known(self) -> bool:
        return self.az_deg is not None and self.el_deg is not None


@dataclass
class MapData:
    kind: str                 # buildings | obstacles | terrain
    path: str
    source: str = "detected: file"


@dataclass
class HostProfile:
    vehicle: Fact = field(default_factory=lambda: Fact(None))        # copter|rover|plane|vtol
    autopilot: Fact = field(default_factory=lambda: Fact(None))      # ardupilot|px4
    firmware: Fact = field(default_factory=lambda: Fact(None))
    frame: Fact = field(default_factory=lambda: Fact(None))
    cruise_speed_mps: Fact = field(default_factory=lambda: Fact(None))
    climb_rate_mps: Fact = field(default_factory=lambda: Fact(None))
    bank_limit_deg: Fact = field(default_factory=lambda: Fact(None))
    decel_mss: Fact = field(default_factory=lambda: Fact(None))      # braking it is set to
    nav_period_s: Fact = field(default_factory=lambda: Fact(None))   # fixed-wing path-following period
    steering: Fact = field(default_factory=lambda: Fact(None))       # rover: car | tank | omni
    min_turn_radius_m: Fact = field(default_factory=lambda: Fact(None))  # car-steered rover
    nav_damping: Fact = field(default_factory=lambda: Fact(None))
    battery_cells: Fact = field(default_factory=lambda: Fact(None))
    battery_mah: Fact = field(default_factory=lambda: Fact(None))
    compute: Fact = field(default_factory=lambda: Fact(None))
    sensors: List[Sensor] = field(default_factory=list)
    maps: List[MapData] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)

    # ---- derived ---------------------------------------------------------
    @property
    def turn_radius_m(self) -> Optional[float]:
        """A fixed-wing's tightest turn: the bank limit's v^2 / (g tan(bank)), or the
        path-following controller's (L1 / NPFG: damping * period * v / 2 pi, the
        sharpest it asks for), whichever is wider."""
        if self.vehicle.value == "rover":
            # A car-steered rover cannot turn on the spot; tank and omni ones can.
            r = self.min_turn_radius_m.value
            return float(r) if self.steering.value == "car" and r else None
        v, b = self.cruise_speed_mps.value, self.bank_limit_deg.value
        if self.vehicle.value not in ("plane", "vtol") or not v or not b:
            return None
        r = float(v) ** 2 / (G * math.tan(math.radians(min(float(b), 80.0))))
        per, damp = self.nav_period_s.value, self.nav_damping.value
        if per:
            r = max(r, float(damp or 0.75) * float(per) * float(v) / (2.0 * math.pi))
        return r

    @property
    def climb_gradient(self) -> Optional[float]:
        v, c = self.cruise_speed_mps.value, self.climb_rate_mps.value
        if not v or not c:
            return None
        return float(c) / float(v)

    def obstacle_sensors(self) -> List[Sensor]:
        return [s for s in self.sensors if s.sees_obstacles]

    def map_kinds(self) -> set:
        return {m.kind for m in self.maps}

    def summary(self) -> str:
        """Plain-words description, one line per thing, with where it came from."""
        def line(label, f, unit=""):
            v = f.value
            if v is None:
                return f"{label}: unknown"
            if isinstance(v, float):
                v = f"{v:.1f}"
            return f"{label}: {v}{unit}  ({f.source})"
        out = [line("vehicle", self.vehicle), line("autopilot", self.autopilot),
               line("firmware", self.firmware), line("frame", self.frame),
               line("cruise speed", self.cruise_speed_mps, " m/s"),
               line("climb rate", self.climb_rate_mps, " m/s"),
               line("bank limit", self.bank_limit_deg, " deg"),
               line("battery cells", self.battery_cells), line("battery", self.battery_mah, " mAh"),
               line("computer", self.compute)]
        if self.steering.value:
            out.append(line("steering", self.steering))
        if self.turn_radius_m:
            out.append(f"tightest turn: {self.turn_radius_m:.1f} m radius  (derived)")
        if not self.sensors:
            out.append("sensors: none found")
        for s in self.sensors:
            where = "pointing unknown" if not s.direction_known() else _direction_words(s.az_deg, s.el_deg)
            rng = f", {s.min_range_m:g}-{s.max_range_m:g} m" if s.max_range_m else ""
            fov = f", {s.hfov_deg:g}x{s.vfov_deg:g} deg" if s.hfov_deg else ""
            out.append(f"sensor: {s.name} ({s.kind}, {where}{fov}{rng})  ({s.source})"
                       + (f" - {s.note}" if s.note else ""))
        for m in self.maps:
            out.append(f"map: {m.kind} {m.path}  ({m.source})")
        out += [f"note: {n}" for n in self.notes]
        return "\n".join(out)


def _direction_words(az, el) -> str:
    if el is not None and el <= -60:
        return "pointing down"
    if el is not None and el >= 60:
        return "pointing up"
    for name, (a, e) in DIRECTIONS.items():
        if e == 0 and abs(((az - a) + 180) % 360 - 180) < 23:
            return f"pointing {name}" + (f", tilted {el:+.0f} deg" if el and abs(el) >= 5 else "")
    return f"pointing az {az:.0f} el {el:.0f} deg"


# --------------------------------------------------------------------------- flight controller
def _p(get, *names):
    """First parameter among `names` the FC has (None if none)."""
    for n in names:
        v = get(n)
        if v is not None:
            return n, float(v)
    return None, None


def detect_fc(prof: HostProfile, vehicle: Optional[str], autopilot: Optional[str],
              get_param: Callable[[str], Optional[float]],
              firmware: Optional[str] = None,
              distance_sensors: Sequence[dict] = (),
              obstacle_distance: bool = False) -> None:
    """Fill the flight-controller part. distance_sensors: DISTANCE_SENSOR messages as
    dicts (orientation, min_distance, max_distance in cm, id); obstacle_distance: an
    OBSTACLE_DISTANCE message was seen."""
    src = "detected: heartbeat"
    if vehicle:
        prof.vehicle = Fact(vehicle, src)
    if autopilot:
        prof.autopilot = Fact(autopilot, src)
    if firmware:
        prof.firmware = Fact(firmware, "detected: AUTOPILOT_VERSION")
    ap = autopilot
    veh = vehicle

    def fact(name, value, scale=1.0):
        return Fact(value * scale, f"detected: parameter {name}") if value is not None else Fact(None)

    if ap == "ardupilot":
        n, q = _p(get_param, "Q_ENABLE")
        if veh == "plane" and q and q > 0:
            prof.vehicle = Fact("vtol", "detected: parameter Q_ENABLE")
            veh = "vtol"
        if veh == "vtol":
            n, fc = _p(get_param, "Q_FRAME_CLASS")
            table = _AP_FRAME_CLASS
        elif veh == "rover":
            n, fc = _p(get_param, "FRAME_CLASS")
            table = _AR_FRAME_CLASS
        elif veh == "plane":
            n, fc, table = None, None, {}
        else:
            n, fc = _p(get_param, "FRAME_CLASS")
            table = _AP_FRAME_CLASS
        if fc is not None:
            prof.frame = Fact(table.get(int(fc), f"class {int(fc)}"), f"detected: parameter {n}")
        if veh in ("plane", "vtol"):
            n, v = _p(get_param, "AIRSPEED_CRUISE")
            if v is None:
                n, v = _p(get_param, "TRIM_ARSPD_CM")
                v = None if v is None else v / 100.0
            prof.cruise_speed_mps = fact(n, v)
            n, b = _p(get_param, "ROLL_LIMIT_DEG")
            if b is None:
                n, b = _p(get_param, "LIM_ROLL_CD")
                b = None if b is None else b / 100.0
            prof.bank_limit_deg = fact(n, b)
            n, c = _p(get_param, "TECS_CLMB_MAX")
            prof.climb_rate_mps = fact(n, c)
            n, t = _p(get_param, "NAVL1_PERIOD")
            prof.nav_period_s = fact(n, t)
            n, d = _p(get_param, "NAVL1_DAMPING")
            prof.nav_damping = fact(n, d)
        elif veh == "rover":
            n, v = _p(get_param, "WP_SPEED", "CRUISE_SPEED")
            prof.cruise_speed_mps = fact(n, v)
            # Braking: ATC_DECEL_MAX (0 = same as ATC_ACCEL_MAX), m/s/s.
            n, d = _p(get_param, "ATC_DECEL_MAX")
            if not d:
                n, d = _p(get_param, "ATC_ACCEL_MAX")
            prof.decel_mss = fact(n, d) if d else Fact(None)
            # Steering: an output set to throttle-left/right (73/74) is skid ("tank")
            # steering; FRAME_TYPE 1-3 is omni; otherwise it steers like a car,
            # down to TURN_RADIUS.
            n, ft = _p(get_param, "FRAME_TYPE")
            skid = next((f"SERVO{i}_FUNCTION" for i in range(1, 17)
                         if (get_param(f"SERVO{i}_FUNCTION") or 0) in (73, 74)), None)
            if ft and ft > 0:
                prof.steering = Fact("omni", f"detected: parameter {n}")
            elif skid:
                prof.steering = Fact("tank", f"detected: parameter {skid}")
            elif get_param("SERVO1_FUNCTION") is not None:
                prof.steering = Fact("car", "detected: no skid-steer outputs")
                prof.min_turn_radius_m = fact(*_p(get_param, "TURN_RADIUS"))
        else:
            # ArduCopter 4.7 renamed these to m/s (WPNAV_SPD); older ones are cm/s.
            n, v = _p(get_param, "WPNAV_SPD")
            prof.cruise_speed_mps = fact(n, v) if v is not None else fact(*_p(get_param, "WPNAV_SPEED"), 0.01)
            n, c = _p(get_param, "WPNAV_SPD_UP")
            prof.climb_rate_mps = fact(n, c) if c is not None else fact(*_p(get_param, "WPNAV_SPEED_UP"), 0.01)
        n, cap = _p(get_param, "BATT_CAPACITY")
        prof.battery_mah = fact(n, cap)
        for i in range(1, 5):
            n, t = _p(get_param, f"RNGFND{i}_TYPE")
            if not t:
                continue
            _, o = _p(get_param, f"RNGFND{i}_ORIENT")
            mn, mx = _p(get_param, f"RNGFND{i}_MAX")           # metres (4.6+)
            if mx is None:
                mn, mx = _p(get_param, f"RNGFND{i}_MAX_CM")
                mx = None if mx is None else mx / 100.0
            az, el = _MAV_ORIENT.get(int(o or 25), (None, None))
            _add_sensor(prof, Sensor("rangefinder", f"rangefinder {i}", az, el, 3.0, 3.0, 0.2,
                                     mx or 0.0, f"detected: parameter RNGFND{i}_TYPE"))
        n, prx = _p(get_param, "PRX1_TYPE")
        if prx:
            _add_sensor(prof, Sensor("proximity", "proximity sensor", 0.0, 0.0, 360.0, 10.0, 0.2,
                                     0.0, "detected: parameter PRX1_TYPE",
                                     note="range not reported; set it in config"))
        n, fl = _p(get_param, "FLOW_TYPE")
        if fl:
            _add_sensor(prof, Sensor("optical_flow", "optical flow", 0.0, -90.0, 42.0, 42.0,
                                     source="detected: parameter FLOW_TYPE"))
        n, ad = _p(get_param, "ADSB_TYPE")
        if ad:
            _add_sensor(prof, Sensor("adsb", "ADS-B receiver", source="detected: parameter ADSB_TYPE"))
    elif ap == "px4":
        n, sa = _p(get_param, "SYS_AUTOSTART")
        if sa:
            prof.frame = Fact(f"airframe {int(sa)}", f"detected: parameter {n}")
        if veh in ("plane", "vtol"):
            n, v = _p(get_param, "FW_AIRSPD_TRIM")
            prof.cruise_speed_mps = fact(n, v)
            n, b = _p(get_param, "FW_R_LIM")
            prof.bank_limit_deg = fact(n, b)
            n, c = _p(get_param, "FW_T_CLMB_MAX")
            prof.climb_rate_mps = fact(n, c)
            n, t = _p(get_param, "NPFG_PERIOD")
            prof.nav_period_s = fact(n, t)
            n, d = _p(get_param, "NPFG_DAMPING")
            prof.nav_damping = fact(n, d)
        elif veh == "rover":
            n, v = _p(get_param, "RO_SPEED_LIM", "GND_SPEED_MAX")
            prof.cruise_speed_mps = fact(n, v)
            # Which rover module runs says how it steers.
            wb, ang = get_param("RA_WHEEL_BASE"), get_param("RA_MAX_STR_ANG")
            if wb is not None:
                prof.steering = Fact("car", "detected: parameter RA_WHEEL_BASE")
                if wb and ang and 0 < float(ang) < 1.5:          # rad
                    prof.min_turn_radius_m = Fact(float(wb) / math.tan(float(ang)),
                                                  "derived: RA_WHEEL_BASE / tan(RA_MAX_STR_ANG)")
            elif get_param("RD_WHEEL_TRACK") is not None:
                prof.steering = Fact("tank", "detected: parameter RD_WHEEL_TRACK")
            elif get_param("RM_WHEEL_TRACK") is not None:
                prof.steering = Fact("omni", "detected: parameter RM_WHEEL_TRACK")
        else:
            n, v = _p(get_param, "MPC_XY_CRUISE")
            prof.cruise_speed_mps = fact(n, v)
            n, c = _p(get_param, "MPC_Z_VEL_MAX_UP")
            prof.climb_rate_mps = fact(n, c)
        n, cells = _p(get_param, "BAT1_N_CELLS")
        prof.battery_cells = fact(n, cells)
        n, cap = _p(get_param, "BAT1_CAPACITY")
        prof.battery_mah = fact(n, cap)
    seen = set()
    for m in distance_sensors:
        key = (m.get("id"), m.get("orientation"))
        if key in seen:
            continue
        seen.add(key)
        az, el = _MAV_ORIENT.get(int(m.get("orientation", 25)), (None, None))
        _add_sensor(prof, Sensor("rangefinder", f"rangefinder id {m.get('id', 0)}", az, el, 3.0, 3.0,
                                 m.get("min_distance", 0) / 100.0, m.get("max_distance", 0) / 100.0,
                                 "detected: DISTANCE_SENSOR message"))
    if obstacle_distance and not any(s.kind == "proximity" for s in prof.sensors):
        _add_sensor(prof, Sensor("proximity", "proximity sensor", 0.0, 0.0, 360.0, 10.0,
                                 source="detected: OBSTACLE_DISTANCE message"))


_AR_FRAME_CLASS = {0: "undefined", 1: "rover", 2: "boat", 3: "balance bot"}
_AP_FRAME_CLASS = {0: "undefined", 1: "quad", 2: "hexa", 3: "octa", 4: "octa-quad", 5: "Y6",
                   6: "heli", 7: "tri", 10: "single", 11: "coax", 12: "bicopter", 15: "scripting"}


def _add_sensor(prof: HostProfile, s: Sensor) -> None:
    # The same rangefinder is reported by parameter and by message: keep the first.
    for o in prof.sensors:
        if o.kind == s.kind == "rangefinder" and o.az_deg == s.az_deg and o.el_deg == s.el_deg:
            if not o.max_range_m and s.max_range_m:
                o.max_range_m, o.min_range_m = s.max_range_m, s.min_range_m
            return
    prof.sensors.append(s)


# --------------------------------------------------------------------------- companion devices
# USB vendor:product -> (kind, name, hfov, vfov, min m, max m, has_imu, note). Ranges are
# what the device is usable to for obstacles, not its spec-sheet maximum.
USB_DEVICES = {
    "8086:0b3a": ("depth_camera", "Intel RealSense D435i", 87, 58, 0.3, 10.0, True, ""),
    "8086:0b07": ("depth_camera", "Intel RealSense D435", 87, 58, 0.3, 10.0, False, ""),
    "8086:0b5c": ("depth_camera", "Intel RealSense D455", 87, 58, 0.6, 15.0, True, ""),
    "8086:0b64": ("depth_camera", "Intel RealSense D405", 87, 58, 0.07, 0.5, True, "close range only"),
    "03e7:2485": ("depth_camera", "Luxonis OAK-D (Myriad X)", 72, 50, 0.7, 12.0, True,
                  "Myriad X chip; most likely an OAK-D stereo camera, check the model"),
    "03e7:f63b": ("depth_camera", "Luxonis OAK-D (Myriad X)", 72, 50, 0.7, 12.0, True,
                  "Myriad X chip; most likely an OAK-D stereo camera, check the model"),
    "0451:bef3": ("radar", "TI mmWave radar (XDS110 board)", 120, 30, 0.5, 50.0, False,
                  "TI debug probe; usually an IWR/AWR radar board"),
}
# Words in /dev/serial/by-id and /dev/v4l/by-id names.
BY_ID_WORDS = [
    (re.compile(r"rplidar|slamtec", re.I), ("lidar_2d", "Slamtec RPLidar", 360, 1, 0.15, 12.0)),
    (re.compile(r"ydlidar", re.I), ("lidar_2d", "YDLidar", 360, 1, 0.12, 10.0)),
    (re.compile(r"ld19|ldrobot|ld06", re.I), ("lidar_2d", "LDRobot lidar", 360, 1, 0.02, 12.0)),
    (re.compile(r"uavionix|pingusb|pingrx", re.I), ("adsb", "uAvionix ADS-B receiver", 0, 0, 0, 0)),
    (re.compile(r"ainstein|us-d1", re.I), ("radar", "Ainstein radar", 43, 8, 0.5, 50.0)),
]


def parse_lsusb(text: str) -> List[Tuple[str, str]]:
    """[(vid:pid, description)] from `lsusb` output."""
    out = []
    for line in text.splitlines():
        m = re.search(r"ID ([0-9a-fA-F]{4}:[0-9a-fA-F]{4})\s*(.*)", line)
        if m:
            out.append((m.group(1).lower(), m.group(2).strip()))
    return out


def detect_devices(prof: HostProfile, lsusb_text: str = "", serial_by_id: Sequence[str] = (),
                   v4l_by_id: Sequence[str] = ()) -> None:
    found_depth = False
    for vidpid, desc in parse_lsusb(lsusb_text):
        if vidpid in USB_DEVICES:
            kind, name, h, v, mn, mx, imu, note = USB_DEVICES[vidpid]
            if any(s.name == name for s in prof.sensors):
                continue
            prof.sensors.append(Sensor(kind, name, None, None, h, v, mn, mx,
                                       f"detected: USB {vidpid}", has_imu=imu, note=note))
            found_depth |= kind == "depth_camera"
    for path in list(serial_by_id) + list(v4l_by_id):
        base = os.path.basename(path)
        for rx, (kind, name, h, v, mn, mx) in BY_ID_WORDS:
            if rx.search(base) and not any(s.name == name for s in prof.sensors):
                az, el = (0.0, 0.0) if h == 360 else (None, None)
                prof.sensors.append(Sensor(kind, name, az, el, h, v, mn, mx, f"detected: {base}"))
    # Plain cameras: one per video device, skipping depth cameras' own streams.
    cams = set()
    for path in v4l_by_id:
        base = os.path.basename(path)
        if not base.endswith("index0") or re.search(r"realsense|oak|luxonis|movidius", base, re.I):
            continue
        cams.add(re.sub(r"-video-index0$", "", base))
    for c in sorted(cams):
        prof.sensors.append(Sensor("camera", c, None, None, 70.0, 55.0, source=f"detected: /dev/v4l/by-id/{c}",
                                   note="field of view assumed 70 deg"))


def direction_from_gravity(accel_cam: Sequence[float]) -> Tuple[float, float]:
    """A depth camera's pointing elevation from its own accelerometer at rest.

    RealSense / OAK IMU frame: x right, y down, z out of the lens. At rest an
    accelerometer reads the reaction to gravity, a vector pointing straight up:
    a level camera reads about (0, -9.8, 0). The lens's elevation is the angle
    between z and that "up": el = asin(a_z / |a|) (-90 = looking straight down).
    Azimuth cannot be told from gravity; it is taken as the vehicle's front."""
    ax, ay, az = (float(v) for v in accel_cam)
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    return 0.0, math.degrees(math.asin(max(-1.0, min(1.0, az / n))))


# --------------------------------------------------------------------------- compute / maps
def detect_compute(prof: HostProfile, model_text: Optional[str] = None) -> None:
    if model_text is None:
        try:
            with open("/proc/device-tree/model", "rb") as f:
                model_text = f.read().decode(errors="replace").strip("\x00\n ")
        except OSError:
            model_text = None
    if model_text:
        prof.compute = Fact(model_text, "detected: /proc/device-tree/model")


MAP_PATTERNS = [("buildings", ("*buildings*.geojson", "*buildings*.json")),
                ("obstacles", ("*obstacle*.csv", "*obstacle*.geojson", "*DOF*.dat")),
                ("terrain", ("*.tif", "*.hgt", "*.dem"))]


def detect_maps(prof: HostProfile, maps_dir: Optional[str]) -> None:
    if not maps_dir or not os.path.isdir(maps_dir):
        return
    for kind, pats in MAP_PATTERNS:
        for pat in pats:
            for p in sorted(glob.glob(os.path.join(maps_dir, "**", pat), recursive=True)):
                prof.maps.append(MapData(kind, p))


# --------------------------------------------------------------------------- config
def apply_config(prof: HostProfile, host_cfg: Optional[dict]) -> None:
    """config.yaml `host:` section. Overrides and gap-filling, e.g.

        host:
          sensors:
            - match: "RealSense"      # name of a detected sensor (substring)
              mount: forward          # forward|back|left|right|up|down, or {az: , el: }
            - kind: lidar_3d          # one detection cannot find (Ethernet)
              name: Livox Mid-360
              mount: up
              hfov: 360
              vfov: 59
              range: [0.1, 40]
          maps:
            - {kind: buildings, path: maps/osm_buildings.geojson}
          cruise_speed: 6.0
    """
    if not host_cfg:
        return
    for key, attr in (("vehicle", "vehicle"), ("cruise_speed", "cruise_speed_mps"),
                      ("climb_rate", "climb_rate_mps"), ("bank_limit", "bank_limit_deg"),
                      ("battery_cells", "battery_cells"), ("battery_mah", "battery_mah")):
        if host_cfg.get(key) is not None:
            setattr(prof, attr, Fact(host_cfg[key], "config"))
    for sc in host_cfg.get("sensors", []) or []:
        az, el = _mount(sc.get("mount"))
        target = None
        if sc.get("match"):
            target = next((s for s in prof.sensors if sc["match"].lower() in s.name.lower()), None)
            if target is None:
                prof.notes.append(f"config names a sensor '{sc['match']}' that was not found")
                continue
        if target is None:
            target = Sensor(sc.get("kind", "camera"), sc.get("name", sc.get("kind", "sensor")),
                            source="config")
            prof.sensors.append(target)
        if az is not None:
            target.az_deg, target.el_deg = az, el
            if target.source != "config":
                target.source += "; mount from config"
        if sc.get("hfov") is not None:
            target.hfov_deg = float(sc["hfov"])
        if sc.get("vfov") is not None:
            target.vfov_deg = float(sc["vfov"])
        if sc.get("range") is not None:
            r = sc["range"]
            target.min_range_m, target.max_range_m = (float(r[0]), float(r[1])) if isinstance(r, (list, tuple)) \
                else (0.0, float(r))
    for mc in host_cfg.get("maps", []) or []:
        prof.maps.append(MapData(mc.get("kind", "obstacles"), str(mc.get("path")), "config"))


def _mount(m):
    if m is None:
        return None, None
    if isinstance(m, str):
        return DIRECTIONS.get(m.lower(), (None, None))
    return float(m.get("az", 0.0)), float(m.get("el", 0.0))


# --------------------------------------------------------------------------- all together
def detect(vehicle=None, autopilot=None, get_param=lambda n: None, firmware=None,
           distance_sensors=(), obstacle_distance=False, lsusb_text=None,
           serial_by_id=None, v4l_by_id=None, model_text=None, maps_dir=None,
           host_cfg=None, gravity: Optional[Callable[[str], Optional[Sequence[float]]]] = None
           ) -> HostProfile:
    """Build the profile. Anything left None is read from this machine (lsusb, /dev,
    /proc). gravity(name) may return a depth camera's resting accelerometer reading,
    which then sets its pointing direction."""
    prof = HostProfile()
    detect_fc(prof, vehicle, autopilot, get_param, firmware, distance_sensors, obstacle_distance)
    if lsusb_text is None:
        try:
            lsusb_text = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=5).stdout
        except Exception:
            lsusb_text = ""
    if serial_by_id is None:
        serial_by_id = glob.glob("/dev/serial/by-id/*")
    if v4l_by_id is None:
        v4l_by_id = glob.glob("/dev/v4l/by-id/*")
    detect_devices(prof, lsusb_text, serial_by_id, v4l_by_id)
    if gravity is not None:
        for s in prof.sensors:
            if s.has_imu and not s.direction_known():
                a = gravity(s.name)
                if a is not None:
                    s.az_deg, s.el_deg = direction_from_gravity(a)
                    s.source += "; pointing from its own accelerometer"
    detect_compute(prof, model_text)
    detect_maps(prof, maps_dir)
    apply_config(prof, host_cfg)
    for s in prof.sensors:
        if s.sees_obstacles and not s.direction_known():
            prof.notes.append(f"{s.name}: pointing direction unknown; set host.sensors mount in config")
    return prof


def detect_from_sdk(sdk, host_cfg=None, maps_dir=None) -> HostProfile:
    """detect() wired to a connected drone_sdk (reads parameters and live messages)."""
    sdk._connect_locked()
    msgs = []
    obstacle = False
    try:
        with sdk._mavlink_lock:
            m = sdk._connect()
            for _ in range(40):
                msg = m.recv_match(type=["DISTANCE_SENSOR", "OBSTACLE_DISTANCE"], blocking=True, timeout=0.05)
                if msg is None:
                    continue
                if msg.get_type() == "OBSTACLE_DISTANCE":
                    obstacle = True
                else:
                    msgs.append(dict(id=msg.id, orientation=msg.orientation,
                                     min_distance=msg.min_distance, max_distance=msg.max_distance))
    except Exception:
        pass
    return detect(vehicle=sdk.vehicle_family(), autopilot=sdk.autopilot_name(),
                  get_param=lambda n: sdk._get_param(n, timeout=1.0),
                  distance_sensors=msgs, obstacle_distance=obstacle,
                  host_cfg=host_cfg, maps_dir=maps_dir)
