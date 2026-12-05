#!/usr/bin/env python3
"""
cuVSLAM stereo-inertial VIO sidecar: D435i IR pair + IMU -> poses over UDP.

The daemon cannot host cuVSLAM: PyCuVSLAM's Orin wheel needs JetPack 6 and
Python 3.10, the daemon runs on the system Python 3.8. So this runs as its own
process, in its own venv, under its own systemd unit
(drone/platforms/orin/VIO_SIDECAR.md), and sends one datagram per tracked
frame to the daemon's vio_bridge.UdpOdometrySource on localhost. The wire
format is vio_bridge's (VIO_UDP_FORMAT); this module imports it from there.

PIPELINE
--------
    source  ->  CuvslamVio (tracker, no I/O)  ->  UdpPoseSender
  RealSenseSource   D435i by serial: IR1 + IR2 (y8, emitter OFF) and the
                    motion module (gyro + accel, accel interpolated onto the
                    gyro times). Intrinsics and extrinsics come from the
                    device; IMU noise from config.
  EurocSource       an EuRoC ASL sequence replayed on the wall clock, so the
                    identical tracker and sender code is scored offline.
  (drone/sim/vio_sim_stereo.py drives the same CuvslamVio from rendered
   images and SITL's IMU for the closed-loop test.)

WHAT IS SENT
------------
  * pose of the LEFT camera's optical frame (x right, y down, z out of the
    lens) - FrameConvention child 'OPTICAL'; the daemon's mount_rpy_deg turns
    it into the aircraft body;
  * in a gravity-aligned world: z DOWN along gravity, x = the horizontal
    direction of the lens axis at levelling, or, for a camera looking within
    60 deg of straight down, of the image's "up" (-y): for a down camera with
    the top of the image toward the nose, x is the nose at start - world 'FRD'.
    Origin: the camera where it was levelled. Levelling waits for the IMU to
    be still (on the ground) or, if it never is, for cuVSLAM's own gravity
    estimate, and is then frozen;
  * velocity in that world (finite difference over two frames), quality =
    tracked features (cap 100); no covariance by default (see CuvslamVio);
  * t_valid = time.monotonic() of the frame's exposure (host clock);
  * LOST while there is no pose (not yet levelled, tracking failed). If the
    pose comes back somewhere the last one could not have got to, the world
    frame is re-chained onto the last good pose and the datagram is flagged
    RESET (reset_counter + 1), so the EKF takes it as a reset.

RUN
---
    # on the aircraft (JetPack 6, ~/vio-venv with cuvslam + pyrealsense2):
    ~/vio-venv/bin/python ~/drone-api/vio_cuvslam.py --config ~/drone-api/config.yaml
    # EuRoC replay (bench; see drone/sim/vio_euroc_replay.py for the scored test):
    python vio_cuvslam.py --source euroc --euroc /data/MH_01_easy/mav0 --port 14660

Python 3.10 (the Orin wheel's). Kept importable on 3.8 for the daemon's
annotation test: cuvslam and pyrealsense2 are imported only when used.
"""
from __future__ import annotations

import argparse
import collections
import csv
import math
import queue
import socket
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, List, Optional, Sequence, Union

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import vio_bridge as vb  # noqa: E402  (the wire format; pure Python)

GRAVITY = 9.80665


def _log(msg):
    print(f"vio_cuvslam: {msg}", flush=True)


# =============================================================================
# Rig description (what cuVSLAM needs; filled from a device or a dataset)
# =============================================================================

@dataclass
class CameraModel:
    """Pinhole intrinsics plus distortion.
    model: 'pinhole' (no distortion), 'brown' (k1, k2, k3, p1, p2) or
    'fisheye' (k1..k4, equidistant)."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    model: str = 'pinhole'
    coeffs: Sequence[float] = ()


@dataclass
class ImuNoise:
    """Continuous-time noise of the IMU (Kalibr / EuRoC convention)."""
    gyroscope_noise_density: float = 1.2e-3       # rad/s/sqrt(Hz)
    gyroscope_random_walk: float = 2.0e-5         # rad/s^2/sqrt(Hz)
    accelerometer_noise_density: float = 7.0e-3   # m/s^2/sqrt(Hz)
    accelerometer_random_walk: float = 3.0e-3     # m/s^3/sqrt(Hz)

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> 'ImuNoise':
        d = dict(d or {})
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"imu_noise: unknown keys {sorted(unknown)}")
        return cls(**{k: float(v) for k, v in d.items()})


@dataclass
class StereoRig:
    """T_left_right: the right camera's pose in the left optical frame
    (p_left = T @ p_right). T_left_imu: the IMU's pose in the left optical
    frame. Both 4x4. The left camera is the rig frame."""
    left: CameraModel
    right: CameraModel
    T_left_right: np.ndarray
    T_left_imu: np.ndarray
    imu_noise: ImuNoise = field(default_factory=ImuNoise)
    imu_rate_hz: float = 200.0


@dataclass
class ImuSample:
    """IMU-frame gyro (rad/s) and specific force (m/s^2; +g UP at rest)."""
    t_ns: int
    gyro: Sequence[float]
    accel: Sequence[float]


@dataclass
class StereoFrame:
    t_ns: int           # sensor clock, shared with ImuSample.t_ns
    t_mono: float       # time.monotonic() of the exposure
    left: np.ndarray    # uint8 HxW
    right: np.ndarray


@dataclass
class VioPose:
    t_ns: int
    t_mono: float
    position: Optional[np.ndarray] = None        # m, levelled world
    R_world_cam: Optional[np.ndarray] = None     # left optical -> levelled world
    velocity: Optional[np.ndarray] = None        # m/s, levelled world
    pose_var: Optional[Sequence[float]] = None   # x, y, z, rx, ry, rz variances
    quality: int = 0
    reset_counter: int = 0
    reset: bool = False
    lost: bool = True
    why: str = ''
    track_ms: float = float('nan')
    raw_world_from_rig: Optional[np.ndarray] = None   # cuVSLAM's own 4x4 (diagnostics)


def _pose_to_T(rotation_xyzw, translation) -> np.ndarray:
    x, y, z, w = (float(c) for c in rotation_xyzw)
    T = np.eye(4)
    T[:3, :3] = np.array(vb.quat_to_matrix((w, x, y, z)))
    T[:3, 3] = np.asarray(translation, dtype=float)
    return T


def _T_to_pose(cuvslam, T: np.ndarray):
    w, x, y, z = vb.matrix_to_quat(tuple(tuple(float(v) for v in row) for row in T[:3, :3]))
    return cuvslam.Pose(rotation=[x, y, z, w], translation=[float(v) for v in T[:3, 3]])


def quat_wxyz(R: np.ndarray):
    return vb.matrix_to_quat(tuple(tuple(float(v) for v in row) for row in R))


# =============================================================================
# The tracker: cuVSLAM + levelling + re-chaining. No I/O, no clocks.
# =============================================================================

class Leveller:
    """Gravity in the IMU frame from a window of still IMU samples (an
    aircraft on the ground before takeoff)."""

    def __init__(self, window_s: float = 0.5, max_gyro_std: float = 0.03, max_gyro_mean: float = 0.15,
                 max_accel_dev: float = 0.4, max_accel_std: float = 0.3):
        self.window_ns = int(window_s * 1e9)
        self.max_gyro_std, self.max_gyro_mean = max_gyro_std, max_gyro_mean   # rad/s (mean allows MEMS bias)
        self.max_accel_dev, self.max_accel_std = max_accel_dev, max_accel_std  # m/s^2
        self.buf = collections.deque()
        self.stats = None     # (gyro std max, |gyro mean|, | |accel mean| - g |, accel std max) of the last check

    def add(self, s: ImuSample):
        self.buf.append((s.t_ns, np.asarray(s.gyro, float), np.asarray(s.accel, float)))
        while self.buf and self.buf[-1][0] - self.buf[0][0] > self.window_ns:
            self.buf.popleft()

    def gravity_imu(self) -> Optional[np.ndarray]:
        """Unit gravity (down) in the IMU frame, or None if not still / not enough data."""
        if len(self.buf) < 20 or self.buf[-1][0] - self.buf[0][0] < 0.8 * self.window_ns:
            return None
        g = np.array([b[1] for b in self.buf])
        a = np.array([b[2] for b in self.buf])
        mean = a.mean(axis=0)
        self.stats = (float(g.std(axis=0).max()), float(np.linalg.norm(g.mean(axis=0))),
                      float(abs(np.linalg.norm(mean) - GRAVITY)), float(a.std(axis=0).max()))
        if (self.stats[0] > self.max_gyro_std or self.stats[1] > self.max_gyro_mean
                or self.stats[2] > self.max_accel_dev or self.stats[3] > self.max_accel_std):
            return None
        return -mean / np.linalg.norm(mean)


def level_rotation(g_world: np.ndarray, lens_world: np.ndarray, up_world: np.ndarray) -> np.ndarray:
    """R_L_w: tracker world -> levelled world (z = gravity, x = lens or image-up
    projected on the horizontal)."""
    z = g_world / np.linalg.norm(g_world)
    for a in (lens_world, up_world):
        h = a - np.dot(a, z) * z
        if np.linalg.norm(h) > 0.5:
            break
    x = h / np.linalg.norm(h)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


class CuvslamVio:
    """cuVSLAM odometry on a stereo rig (+ IMU), producing VioPose in the
    levelled world. Feed add_imu() and track() in timestamp order."""

    def __init__(self, rig: StereoRig, inertial: bool = True, async_sba: bool = True,
                 rectified: bool = False, level_window_s: float = 0.5,
                 continuity_m: float = 0.5, continuity_deg: float = 10.0, warm_up: bool = True,
                 send_covariance: bool = False):
        import cuvslam
        self.cuvslam = cuvslam
        self.rig = rig
        self.inertial = inertial
        mode = cuvslam.Tracker.OdometryMode.Inertial if inertial else cuvslam.Tracker.OdometryMode.Multicamera
        cfg = cuvslam.Tracker.OdometryConfig(async_sba=async_sba, rectified_stereo_camera=rectified,
                                             odometry_mode=mode, enable_observations_export=True,
                                             enable_landmarks_export=False)
        if warm_up:
            cuvslam.warm_up_gpu()
        self._cfg, self._level_window_s = cfg, level_window_s
        self.tracker = cuvslam.Tracker(self._build_rig(rig), cfg)
        self.R_left_imu = np.asarray(rig.T_left_imu, float)[:3, :3]
        self.leveller = Leveller(level_window_s)
        self.hover_leveller = None    # after restart(): see there
        self.continuity_m, self.continuity_deg = continuity_m, continuity_deg
        # cuVSLAM's pose covariance is the uncertainty of the pose relative to the
        # start, and before its IMU initialises it grows without bound on a vehicle
        # sitting still (past 1 m std in ~30 s in SITL), which would trip the
        # bridge's max_pos_std_m gate before takeoff. Off by default: the FC then
        # uses VISO_POS_M_NSE. pose_var is still computed for diagnostics.
        self.send_covariance = send_covariance
        self.last_pose_var = None
        self.R_L_w = None             # levelled <- tracker world
        self.levelled_by = None
        self.p0_w = None              # levelled origin, in tracker world
        self.reset_counter = 0
        self._pending_reset = False
        self._was_lost = False
        self._last_good = None        # (t_ns, p_L, R_L_cam, T_w_rig)
        self._prev_p = collections.deque(maxlen=3)   # (t_ns, p_L) for velocity
        self._last_imu_ns = -1
        self._last_frame_ns = -1
        self.stats = collections.Counter()

    def _build_rig(self, rig: StereoRig):
        cv = self.cuvslam
        cams = []
        for cam, T in ((rig.left, np.eye(4)), (rig.right, np.asarray(rig.T_left_right, float))):
            c = cv.Camera()
            c.size = [int(cam.width), int(cam.height)]
            c.focal = [float(cam.fx), float(cam.fy)]
            c.principal = [float(cam.cx), float(cam.cy)]
            model = cam.model.lower()
            coeffs = [float(k) for k in cam.coeffs]
            if model == 'pinhole' or (model == 'brown' and not any(coeffs)):
                c.distortion = cv.Distortion(cv.Distortion.Model.Pinhole, [])
            elif model == 'brown':
                c.distortion = cv.Distortion(cv.Distortion.Model.Brown, (coeffs + [0.0] * 5)[:5])
            elif model == 'fisheye':
                c.distortion = cv.Distortion(cv.Distortion.Model.Fisheye, coeffs[:4])
            else:
                raise ValueError(f"camera model {cam.model!r}")
            c.rig_from_camera = _T_to_pose(cv, T)
            cams.append(c)
        r = cv.Rig()
        r.cameras = cams
        # The IMU calibration is given in stereo-only mode too (harmless there).
        imu = cv.ImuCalibration()
        imu.rig_from_imu = _T_to_pose(cv, np.asarray(rig.T_left_imu, float))
        n = rig.imu_noise
        imu.gyroscope_noise_density = n.gyroscope_noise_density
        imu.gyroscope_random_walk = n.gyroscope_random_walk
        imu.accelerometer_noise_density = n.accelerometer_noise_density
        imu.accelerometer_random_walk = n.accelerometer_random_walk
        imu.frequency = float(rig.imu_rate_hz)
        r.imus = [imu]
        return r

    def restart(self):
        """Drop the tracker and start a new one: a new world, levelled again
        (still IMU, else cuVSLAM's gravity once its IMU has initialised). The
        first pose after it is flagged RESET with reset_counter + 1. Call from
        the thread that calls track(). vio_handover asks for this (control
        datagram VIO_CMD_RESTART) once the camera has climbed clear of the
        ground: a track started near the ground stays mis-scaled."""
        self.tracker = self.cuvslam.Tracker(self._build_rig(self.rig), self._cfg)
        self.leveller = Leveller(self._level_window_s)
        # In flight the IMU is never still enough for the strict leveller, and
        # cuVSLAM's own gravity needs motion to initialise (none in a hover: in
        # SITL it never came within 15 s). So after a restart the world may also
        # be levelled from a 1 s IMU average while roughly hovering: the mean
        # specific force is gravity to within the mean acceleration
        # (0.1 m/s^2 -> 0.6 deg). The gyro's spread is not checked: rotor
        # vibration makes it large in any hover (SITL's: 1.8-1.9 rad/s std with
        # a 0.04-0.09 rad/s mean); its mean says whether the aircraft is turning.
        self.hover_leveller = Leveller(window_s=1.0, max_gyro_std=math.inf, max_gyro_mean=0.25,
                                       max_accel_dev=0.6, max_accel_std=1.5)
        self.R_L_w = self.p0_w = self.levelled_by = None
        self._was_lost = False
        self._last_good = None
        self._prev_p.clear()
        self._pending_reset = True
        self.stats['restarts'] += 1

    # -- input ---------------------------------------------------------------
    def add_imu(self, s: ImuSample) -> bool:
        # cuVSLAM: IMU and frames in non-decreasing time order, frames strictly increasing
        if s.t_ns < max(self._last_imu_ns, self._last_frame_ns):
            self.stats['imu_out_of_order'] += 1
            return False
        self._last_imu_ns = s.t_ns
        self.leveller.add(s)
        if self.hover_leveller is not None:
            self.hover_leveller.add(s)
        if self.inertial:
            m = self.cuvslam.ImuMeasurement()
            m.timestamp_ns = int(s.t_ns)
            m.angular_velocities = np.asarray(s.gyro, dtype=float)
            m.linear_accelerations = np.asarray(s.accel, dtype=float)
            self.tracker.register_imu_measurement(0, m)
        return True

    def track(self, f: StereoFrame) -> VioPose:
        out = VioPose(t_ns=f.t_ns, t_mono=f.t_mono, reset_counter=self.reset_counter)
        if f.t_ns <= self._last_frame_ns or f.t_ns < self._last_imu_ns:
            self.stats['frame_out_of_order'] += 1
            out.why = 'frame out of order'
            return out
        self._last_frame_ns = f.t_ns
        t1 = time.perf_counter()
        est, _ = self.tracker.track(int(f.t_ns), [f.left, f.right])
        out.track_ms = (time.perf_counter() - t1) * 1e3
        self.stats['frames'] += 1
        wfr = est.world_from_rig
        if wfr is None:
            self.stats['lost'] += 1
            self._was_lost = True
            out.why = 'tracking lost'
            return out
        T_w_rig = _pose_to_T(wfr.pose.rotation, wfr.pose.translation)
        out.raw_world_from_rig = T_w_rig
        if self.R_L_w is None and not self._level(T_w_rig):
            self.stats['waiting_level'] += 1
            hl = self.hover_leveller
            out.why = ('waiting to level (keep the camera still)' if hl is None or hl.stats is None else
                       'waiting to level in flight: gyro std %.3f, |gyro mean| %.3f rad/s, accel dev %.2f, '
                       'std %.2f m/s^2' % hl.stats)
            return out
        if self._was_lost:
            self._check_continuity(T_w_rig)
            self._was_lost = False
        p_L = self.R_L_w @ (T_w_rig[:3, 3] - self.p0_w)
        R_L_cam = self.R_L_w @ T_w_rig[:3, :3]
        out.position, out.R_world_cam = p_L, R_L_cam
        out.velocity = self._velocity(f.t_ns, p_L)
        self.last_pose_var = self._pose_var(wfr)
        out.pose_var = self.last_pose_var if self.send_covariance else None
        out.quality = self._quality()
        if self._pending_reset:
            self.reset_counter += 1
            out.reset = True
            self._pending_reset = False
            self._prev_p.clear()
            out.velocity = None
        out.reset_counter = self.reset_counter
        out.lost = False
        self._last_good = (f.t_ns, p_L, R_L_cam, T_w_rig)
        self.stats['poses'] += 1
        return out

    # -- internals -----------------------------------------------------------
    def _level(self, T_w_rig: np.ndarray) -> bool:
        """Freeze the levelled world: gravity from a still IMU (on the ground)
        or, while moving, cuVSLAM's own estimate once its IMU has initialised
        (get_last_gravity(): gravity in the CURRENT rig frame, measured)."""
        R_w_rig = T_w_rig[:3, :3]
        g_imu = self.leveller.gravity_imu()
        if g_imu is not None:
            g_rig, how = self.R_left_imu @ g_imu, 'still IMU'
        else:
            g = self.tracker.get_last_gravity() if self.inertial else None
            g_hover = None if self.hover_leveller is None else self.hover_leveller.gravity_imu()
            if g is not None:
                g_rig, how = np.asarray(g, float), "cuVSLAM's gravity estimate"
            elif g_hover is not None:
                g_rig, how = self.R_left_imu @ g_hover, 'IMU average in flight'
            else:
                return False
        g_w = R_w_rig @ (g_rig / np.linalg.norm(g_rig))
        self.R_L_w = level_rotation(g_w, R_w_rig @ np.array([0.0, 0.0, 1.0]),
                                    R_w_rig @ np.array([0.0, -1.0, 0.0]))
        self.p0_w = T_w_rig[:3, 3].copy()
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float((self.R_L_w @ R_w_rig)[2, 2])))))
        self.levelled_by = how
        _log(f"levelled from {how}: lens axis {tilt:.1f} deg from straight down")
        return True

    def _check_continuity(self, T_w_rig: np.ndarray):
        """Back from a loss: if the pose is not where the last good one could
        be, the tracker started a new world - chain it onto the last pose."""
        if self._last_good is None:
            return
        t_last, p_last, R_last, T_last = self._last_good
        d = np.linalg.norm(T_w_rig[:3, 3] - T_last[:3, 3])
        dR = T_last[:3, :3].T @ T_w_rig[:3, :3]
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
        self.stats['recoveries'] += 1
        if d <= self.continuity_m and ang <= self.continuity_deg:
            return
        # new world: map this pose onto the last good one (the motion during the gap is lost)
        R_L_w = R_last @ T_w_rig[:3, :3].T
        self.R_L_w = R_L_w
        self.p0_w = T_w_rig[:3, 3] - R_L_w.T @ p_last
        self._pending_reset = True
        self.stats['rechained'] += 1
        _log(f"tracker world changed after a loss ({d:.2f} m, {ang:.1f} deg): re-chained, reset")

    def _velocity(self, t_ns: int, p: np.ndarray) -> Optional[np.ndarray]:
        self._prev_p.append((t_ns, p))
        if len(self._prev_p) < 3:
            return None
        t0, p0 = self._prev_p[0]
        dt = (t_ns - t0) * 1e-9
        return (p - p0) / dt if dt > 1e-3 else None

    def _pose_var(self, wfr) -> Optional[List[float]]:
        try:
            c = np.asarray(wfr.covariance_xyz_rpy, float).reshape(6, 6)
        except Exception:
            return None
        if not np.all(np.isfinite(c)) or not c.any():
            return None
        R = self.R_L_w
        pos = R @ c[:3, :3] @ R.T
        rot = R @ c[3:, 3:] @ R.T
        return [float(v) for v in list(np.diag(pos)) + list(np.diag(rot))]

    def _quality(self) -> int:
        """Features tracked in the left image, capped at 100 (cuVSLAM reports
        no quality of its own; 200 to 450 is normal on EuRoC)."""
        try:
            n = len(self.tracker.get_last_observations(0))
        except Exception:
            return 0
        return int(max(1, min(100, n)))


# =============================================================================
# Output
# =============================================================================

class UdpPoseSender:
    """VioPose -> vio_bridge datagram on localhost."""

    def __init__(self, port: int = vb.VIO_UDP_DEFAULT_PORT, host: str = '127.0.0.1'):
        self.addr = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, p: VioPose) -> bytes:
        self.seq += 1
        if p.lost:
            d = vb.VioDatagram(seq=self.seq, t_valid=p.t_mono, t_sent=time.monotonic(),
                               position=(0.0, 0.0, 0.0), orientation=(1.0, 0.0, 0.0, 0.0),
                               quality=-1, reset_counter=p.reset_counter, lost=True,
                               track_ms=p.track_ms)
        else:
            d = vb.VioDatagram(seq=self.seq, t_valid=p.t_mono, t_sent=time.monotonic(),
                               position=tuple(float(v) for v in p.position),
                               orientation=quat_wxyz(p.R_world_cam),
                               velocity=None if p.velocity is None else tuple(float(v) for v in p.velocity),
                               pose_var=p.pose_var, quality=p.quality, reset_counter=p.reset_counter,
                               reset=p.reset, track_ms=p.track_ms)
        raw = vb.encode_vio_datagram(d)
        try:
            self.sock.sendto(raw, self.addr)
        except OSError as e:          # daemon not up yet: keep tracking
            _log(f"send failed: {e}")
        return raw


# =============================================================================
# Sources (each yields ImuSample / StereoFrame in timestamp order)
# =============================================================================

Item = Union[ImuSample, StereoFrame]


class ControlListener:
    """Receives the daemon's control datagrams (vio_bridge VIO_CTL_FORMAT) on
    127.0.0.1:port. pending() returns the commands that arrived since the last
    call; the tracking loop acts on them between frames."""

    def __init__(self, port: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', int(port)))
        self.sock.setblocking(False)
        self.port = self.sock.getsockname()[1]

    def pending(self) -> List[tuple]:
        out = []
        while True:
            try:
                data = self.sock.recv(64)
            except (BlockingIOError, InterruptedError):
                return out
            except OSError:
                return out
            try:
                out.append(vb.decode_vio_control(data))
            except ValueError as e:
                _log(f"control: dropped {e}")

    def close(self):
        self.sock.close()


def apply_control(vio: 'CuvslamVio', control: Optional[ControlListener]):
    if control is None:
        return
    for cmd, rid in control.pending():
        if cmd == vb.VIO_CMD_RESTART:
            vio.restart()
            _log(f"tracker restarted (request {rid}); levelling again")


class ImuCombiner:
    """D435i gyro and accel are separate streams at different rates: emit one
    ImuSample per gyro sample with the accel linearly interpolated at its time
    (realsense-ros' linear_interpolation). A gyro sample waits for an accel
    sample after it, up to max_wait_ns, then takes the newest accel."""

    def __init__(self, max_wait_ns: int = 30_000_000):
        self.accel = collections.deque(maxlen=64)   # (t_ns, xyz)
        self.gyro = collections.deque()
        self.max_wait_ns = max_wait_ns

    def add_accel(self, t_ns: int, xyz) -> List[ImuSample]:
        self.accel.append((t_ns, np.asarray(xyz, float)))
        return self._drain(t_ns)

    def add_gyro(self, t_ns: int, xyz) -> List[ImuSample]:
        self.gyro.append((t_ns, np.asarray(xyz, float)))
        return self._drain(t_ns)

    def _accel_at(self, t: int):
        a = self.accel
        for i in range(len(a) - 1, 0, -1):
            t0, v0 = a[i - 1]
            t1, v1 = a[i]
            if t0 <= t <= t1:
                w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return v0 + w * (v1 - v0)
        return None

    def _drain(self, now_ns: int) -> List[ImuSample]:
        out = []
        while self.gyro and self.accel:
            t, g = self.gyro[0]
            acc = self._accel_at(t)
            if acc is None:
                if self.accel[-1][0] < t and now_ns - t < self.max_wait_ns:
                    break                       # wait for an accel sample after it
                acc = self.accel[-1][1] if self.accel[-1][0] < t else self.accel[0][1]
            self.gyro.popleft()
            out.append(ImuSample(t, g, acc))
        return out


def _rs_T(extr) -> np.ndarray:
    """librealsense extrinsics (column-major rotation): p_to = R p_from + t."""
    T = np.eye(4)
    T[:3, :3] = np.array(extr.rotation, float).reshape(3, 3).T
    T[:3, 3] = np.array(extr.translation, float)
    return T


class RealSenseSource:
    """A D435i, chosen by serial: IR1 + IR2 (y8, emitter off) + gyro + accel,
    timestamps on the host clock (global time)."""

    def __init__(self, serial: str = '', width: int = 848, height: int = 480, fps: int = 30,
                 gyro_hz: int = 200, accel_hz: int = 250, imu_noise: Optional[ImuNoise] = None):
        import pyrealsense2 as rs
        self.rs = rs
        ctx = rs.context()
        devs = [d for d in ctx.query_devices()
                if 'D435I' in d.get_info(rs.camera_info.name).upper().replace(' ', '')]
        serials = [d.get_info(rs.camera_info.serial_number) for d in devs]
        if serial:
            if serial not in serials:
                raise RuntimeError(f"D435i {serial} not found (D435i present: {serials or 'none'})")
        elif len(serials) == 1:
            serial = serials[0]
        else:
            raise RuntimeError(f"set vio.sidecar.camera_serial: D435i present: {serials or 'none'}")
        self.serial = serial
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.infrared, 1, width, height, rs.format.y8, fps)
        cfg.enable_stream(rs.stream.infrared, 2, width, height, rs.format.y8, fps)
        cfg.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, gyro_hz)
        cfg.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, accel_hz)
        self.pipe = rs.pipeline(ctx)
        self.q = queue.Queue(maxsize=2000)
        self.comb = ImuCombiner()
        self.profile = self.pipe.start(cfg, self._on_frame)
        dev = self.profile.get_device()
        for s in dev.query_sensors():
            if s.supports(rs.option.global_time_enabled):
                s.set_option(rs.option.global_time_enabled, 1)
            if s.supports(rs.option.emitter_enabled):
                s.set_option(rs.option.emitter_enabled, 0)     # no dot pattern in the IR images
        ir1 = self.profile.get_stream(rs.stream.infrared, 1).as_video_stream_profile()
        ir2 = self.profile.get_stream(rs.stream.infrared, 2).as_video_stream_profile()
        gyro = self.profile.get_stream(rs.stream.gyro)
        self.rig = StereoRig(
            left=self._camera(ir1.get_intrinsics()), right=self._camera(ir2.get_intrinsics()),
            T_left_right=_rs_T(ir2.get_extrinsics_to(ir1)),
            T_left_imu=_rs_T(gyro.get_extrinsics_to(ir1)),
            imu_noise=imu_noise or ImuNoise(), imu_rate_hz=float(gyro_hz))
        _log(f"D435i {serial}: IR {width}x{height}@{fps} emitter off, gyro {gyro_hz} Hz, accel {accel_hz} Hz, "
             f"baseline {np.linalg.norm(self.rig.T_left_right[:3, 3]) * 1e3:.1f} mm")

    def _camera(self, i) -> CameraModel:
        rs = self.rs
        c = list(i.coeffs)   # k1, k2, p1, p2, k3
        if i.model in (rs.distortion.brown_conrady, rs.distortion.inverse_brown_conrady,
                       rs.distortion.modified_brown_conrady):
            return CameraModel(i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, 'brown',
                               [c[0], c[1], c[4], c[2], c[3]])
        if i.model == rs.distortion.kannala_brandt4:
            return CameraModel(i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, 'fisheye', c[:4])
        return CameraModel(i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, 'pinhole', [])

    @staticmethod
    def _host_ms_to(ts_ms: float):
        now_wall, now_mono = time.time(), time.monotonic()
        return int(ts_ms * 1e6), now_mono - (now_wall - ts_ms * 1e-3)

    def _on_frame(self, frame):
        rs = self.rs
        try:
            if frame.is_frameset():
                fs = frame.as_frameset()
                l, r = fs.get_infrared_frame(1), fs.get_infrared_frame(2)
                if not l or not r:
                    return
                t_ns, t_mono = self._host_ms_to(l.get_timestamp())
                self.q.put_nowait(StereoFrame(t_ns, t_mono, np.asanyarray(l.get_data()).copy(),
                                              np.asanyarray(r.get_data()).copy()))
                return
            st = frame.get_profile().stream_type()
            m = frame.as_motion_frame().get_motion_data()
            t_ns = int(frame.get_timestamp() * 1e6)
            if st == rs.stream.gyro:
                for s in self.comb.add_gyro(t_ns, (m.x, m.y, m.z)):
                    self.q.put_nowait(s)
            elif st == rs.stream.accel:
                for s in self.comb.add_accel(t_ns, (m.x, m.y, m.z)):
                    self.q.put_nowait(s)
        except queue.Full:
            pass

    def items(self, stop: threading.Event) -> Iterator[Item]:
        """Time-ordered: IMU up to each frame's time, then the frame."""
        imu = []
        while not stop.is_set():
            try:
                it = self.q.get(timeout=0.5)
            except queue.Empty:
                _log("no data from the camera for 0.5 s")
                continue
            if isinstance(it, ImuSample):
                imu.append(it)
                continue
            imu.sort(key=lambda s: s.t_ns)
            while imu and imu[0].t_ns <= it.t_ns:
                yield imu.pop(0)
            yield it

    def close(self):
        try:
            self.pipe.stop()
        except Exception:
            pass


# -- EuRoC ASL replay ----------------------------------------------------------

def _yaml(path):
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)


def _T_BS(d) -> np.ndarray:
    return np.array(d['T_BS']['data'], float).reshape(4, 4)


def load_euroc_rig(mav0: Union[str, Path], calib_dir: Optional[Union[str, Path]] = None,
                   imu_noise: Optional[ImuNoise] = None) -> StereoRig:
    """The rig of an EuRoC sequence. calib_dir=None: the dataset's own
    sensor.yaml files (radtan -> Brown, extrinsics in the body frame).
    calib_dir: a directory with sensor_cam0/cam1/imu0.yaml whose T_BS are
    already relative to cam0 and whose cameras are equidistant fisheye (the
    recalibration shipped with cuVSLAM's EuRoC example - not in this repo)."""
    mav0 = Path(mav0)
    if calib_dir is None:
        c0, c1 = _yaml(mav0 / 'cam0' / 'sensor.yaml'), _yaml(mav0 / 'cam1' / 'sensor.yaml')
        imu = _yaml(mav0 / 'imu0' / 'sensor.yaml')
        inv0 = np.linalg.inv(_T_BS(c0))
        T_lr, T_li = inv0 @ _T_BS(c1), inv0 @ _T_BS(imu)

        def cam(d):
            k1, k2, p1, p2 = d['distortion_coefficients'][:4]
            return CameraModel(*d['resolution'], *d['intrinsics'], 'brown', [k1, k2, 0.0, p1, p2])
    else:
        calib_dir = Path(calib_dir)
        c0, c1 = _yaml(calib_dir / 'sensor_cam0.yaml'), _yaml(calib_dir / 'sensor_cam1.yaml')
        imu = _yaml(calib_dir / 'sensor_imu0.yaml')
        T_lr, T_li = _T_BS(c1), _T_BS(imu)

        def cam(d):
            return CameraModel(*d['resolution'], *d['intrinsics'], 'fisheye', d['distortion_coefficients'])
    noise = imu_noise or ImuNoise(imu['gyroscope_noise_density'], imu['gyroscope_random_walk'],
                                  imu['accelerometer_noise_density'], imu['accelerometer_random_walk'])
    return StereoRig(cam(c0), cam(c1), T_lr, T_li, noise, float(imu['rate_hz']))


def _csv_rows(path):
    with open(path) as f:
        return [r for r in csv.reader(f) if r and not r[0].startswith('#')]


class EurocSource:
    """Replays an EuRoC sequence (cam0, cam1, imu0) in timestamp order.
    Frame k's t_mono is start_mono + (t_k - t_first) (sequence seconds on
    the monotonic clock); with realtime it is also yielded no earlier than
    that, so the tracker sees the camera's real rate."""

    def __init__(self, mav0: Union[str, Path], realtime: bool = True, start_mono: Optional[float] = None,
                 max_seconds: Optional[float] = None):
        self.mav0 = Path(mav0)
        self.realtime = realtime
        cam0 = {int(r[0]): r[1] for r in _csv_rows(self.mav0 / 'cam0' / 'data.csv')}
        cam1 = {int(r[0]): r[1] for r in _csv_rows(self.mav0 / 'cam1' / 'data.csv')}
        both = sorted(set(cam0) & set(cam1))      # V1_02 has one unpaired cam1 frame
        self.frames = [(t, cam0[t], cam1[t]) for t in both]
        self.unpaired = len(set(cam0) ^ set(cam1))
        self.imu = [(int(r[0]), [float(v) for v in r[1:4]], [float(v) for v in r[4:7]])
                    for r in _csv_rows(self.mav0 / 'imu0' / 'data.csv')]
        self.t_first = self.first_timestamp(self.mav0)
        if max_seconds is not None:
            end = self.t_first + int(max_seconds * 1e9)
            self.frames = [f for f in self.frames if f[0] <= end]
            self.imu = [s for s in self.imu if s[0] <= end]
        self.start_mono = time.monotonic() + 1.0 if start_mono is None else start_mono

    @staticmethod
    def first_timestamp(mav0) -> int:
        mav0 = Path(mav0)
        return min(int(_csv_rows(mav0 / 'imu0' / 'data.csv')[0][0]),
                   int(_csv_rows(mav0 / 'cam0' / 'data.csv')[0][0]))

    def mono(self, t_ns: int) -> float:
        return self.start_mono + (t_ns - self.t_first) * 1e-9

    def items(self, stop: threading.Event) -> Iterator[Item]:
        from PIL import Image
        imu_i = 0
        for t, f0, f1 in self.frames:
            while imu_i < len(self.imu) and self.imu[imu_i][0] <= t:
                ts, g, a = self.imu[imu_i]
                imu_i += 1
                yield ImuSample(ts, g, a)
            left = np.array(Image.open(self.mav0 / 'cam0' / 'data' / f0))
            right = np.array(Image.open(self.mav0 / 'cam1' / 'data' / f1))
            t_mono = self.mono(t)
            if self.realtime:
                lag = t_mono - time.monotonic()
                if lag > 0:
                    time.sleep(lag)
            if stop.is_set():
                return
            yield StereoFrame(t, t_mono, left, right)

    def close(self):
        pass


# =============================================================================
# Main loop
# =============================================================================

def run(source, vio: CuvslamVio, sender: UdpPoseSender, stop: threading.Event,
        status_every_s: float = 10.0, on_pose=None,
        control: Optional[ControlListener] = None) -> collections.Counter:
    last_status = time.monotonic()
    last_why = None
    ms = []
    for it in source.items(stop):
        if isinstance(it, ImuSample):
            vio.add_imu(it)
            continue
        apply_control(vio, control)
        p = vio.track(it)
        sender.send(p)
        if on_pose is not None:
            on_pose(p)
        if p.lost and p.why != last_why:
            _log(f"no pose: {p.why}")
        last_why = p.why if p.lost else None
        if math.isfinite(p.track_ms):
            ms.append(p.track_ms)
        now = time.monotonic()
        if now - last_status >= status_every_s:
            last_status = now
            st = dict(vio.stats)
            med = float(np.median(ms)) if ms else float('nan')
            _log(f"{st} track median {med:.2f} ms, quality {p.quality}, resets {vio.reset_counter}")
            ms = []
    return vio.stats


def load_config(path: Optional[str]) -> dict:
    if not path:
        return {}
    cfg = _yaml(path) or {}
    return cfg.get('vio') or {}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', help="config.yaml (reads its vio: section)")
    ap.add_argument('--source', choices=['realsense', 'euroc'], default='realsense')
    ap.add_argument('--euroc', help="EuRoC mav0 directory (--source euroc)")
    ap.add_argument('--euroc-calib', help="directory with cam0-relative fisheye sensor_*.yaml (else the dataset's own)")
    ap.add_argument('--start-mono', type=float, help="EuRoC: time.monotonic() at which the sequence starts")
    ap.add_argument('--max-seconds', type=float)
    ap.add_argument('--as-fast', action='store_true', help="EuRoC: do not pace on the wall clock")
    ap.add_argument('--port', type=int, help="UDP port on 127.0.0.1 (default: vio.udp_port or 14660)")
    ap.add_argument('--control-port', type=int,
                    help="control datagrams in (default: vio.handover.control_port or port + 1; 0 = none)")
    ap.add_argument('--serial', help="D435i serial (default: vio.sidecar.camera_serial)")
    ap.add_argument('--stereo-only', action='store_true', help="no IMU in the tracker (not for flight)")
    ap.add_argument('--sync-sba', action='store_true', help="bundle adjustment on the tracking thread")
    a = ap.parse_args(argv)

    cfg = load_config(a.config)
    side = cfg.get('sidecar') or {}
    port = a.port or int(cfg.get('udp_port', vb.VIO_UDP_DEFAULT_PORT))
    noise = ImuNoise.from_dict(side.get('imu_noise')) if side.get('imu_noise') else None
    async_sba = (not a.sync_sba) and bool(side.get('async_sba', True))
    if a.source == 'realsense':
        src = RealSenseSource(a.serial or side.get('camera_serial', ''), int(side.get('width', 848)),
                              int(side.get('height', 480)), int(side.get('fps', 30)),
                              int(side.get('gyro_hz', 200)), int(side.get('accel_hz', 250)), noise)
        vio = CuvslamVio(src.rig, inertial=not a.stereo_only, async_sba=async_sba)
    else:
        if not a.euroc:
            ap.error('--source euroc needs --euroc')
        # the tracker first: its GPU start-up must not eat into the replay's clock
        vio = CuvslamVio(load_euroc_rig(a.euroc, a.euroc_calib, noise), inertial=not a.stereo_only,
                         async_sba=async_sba)
        src = EurocSource(a.euroc, realtime=not a.as_fast, start_mono=a.start_mono, max_seconds=a.max_seconds)
        _log(f"EuRoC {a.euroc}: {len(src.frames)} stereo frames ({src.unpaired} unpaired dropped), "
             f"{len(src.imu)} IMU samples, start_mono {src.start_mono:.6f}")
    _log(f"cuVSLAM {vio.cuvslam.get_version()[0]}, {'stereo-inertial' if vio.inertial else 'stereo'}, "
         f"{'async' if async_sba else 'sync'} SBA -> UDP 127.0.0.1:{port}")
    sender = UdpPoseSender(port)
    cport = a.control_port if a.control_port is not None else int(
        (cfg.get('handover') or {}).get('control_port', port + 1))
    control = ControlListener(cport) if cport else None
    if control is not None:
        _log(f"control datagrams on 127.0.0.1:{control.port}")
    stop = threading.Event()
    import signal
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        stats = run(src, vio, sender, stop, control=control)
    except KeyboardInterrupt:
        stats = vio.stats
    finally:
        src.close()
        if control is not None:
            control.close()
    _log(f"done: {dict(stats)}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
