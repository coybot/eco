"""depthnav: a learned depth-image obstacle-avoidance controller for the onboard L5 loop.

Selectable, NOT the default. ``onboard_l5.OnboardL5Runtime`` flies
``l5_core.reactive_goto_controller`` unless config.yaml asks for this one
(``autonomy_fallback.controller: {type: depthnav, ...}``; see autonomy_fallback).
Results against the default are in drone/sim/results/depthnav/RESULTS.md.

What the policy is. rislab/depthnav (arXiv 2509.08177, MIT, @28017c9) policy
``small_yaw``, trained from scratch by us in depthnav's own Habitat simulator
(level-1 ring-of-cubes / ring-of-walls scenes, point-mass dynamics) and exported
with ``drone/training/depthnav_export.py``. Weights are not in this repo; place
the ONNX with ``drone/models/setup_models.py --depthnav-onnx PATH``.

What the policy sees (read from depthnav's source, not guessed):
  * depth: 72 x 128 (H x W) planar z-depth in metres from a pinhole camera with a
    89 deg horizontal FOV (Habitat's default ``hfov``; vertical ~57.9 deg), facing
    body-forward and fixed to the body, so it tilts with the vehicle. Pixels that
    are NaN, nearer than ``near`` or beyond ``far`` read ``far``. Training used
    near 0.25 m / far 20 m; depthnav's eval config, which gave our 98.1 % held-out
    success, uses near 0.05 m / far 10 m (the default here). Inside the network the
    image becomes inverse depth and is max-pooled to 12 x 16, so the nearest return
    in each 6 x 8 pixel block is what counts.
  * state (7): [qw, qx, qy, qz, vx, vy, vz]. The body attitude and the velocity
    (m/s) in depthnav's START frame: z up, x the horizontal direction from the
    vehicle to the goal when the episode started. qw >= 0. In depthnav's point-mass
    model the body z axis IS the commanded thrust direction and body x is the
    commanded heading, which is how the attitude is formed here as well.
  * target (4): [target velocity (3), 1 / max(distance, 0.5)]. The target velocity is
    1.5 * (goal - position), its norm capped at the target speed (1-5 m/s in
    training), in the START frame, m/s; the last term is 1/m.

What it outputs, at 50 Hz (ctrl_dt 0.02 s):
  * [ax, ay, az]: mass-normalised thrust in the START frame, m/s^2. Gravity is NOT
    included: the vehicle's acceleration is thrust + (0, 0, -9.81). Hover is
    (0, 0, 9.81). (Training randomised gravity by N(0, 1.5) m/s^2 on z.)
  * yaw: the heading to hold, rad, in the START frame, in [-pi, pi] (action type
    THRUST_YAW: an absolute heading, not a rate).

How it becomes an L5 setpoint. The L5 runtime sends body velocity + yaw rate to
ArduPilot (MAV_FRAME_BODY_OFFSET_NED). Each control tick (``control_dt``, 0.1 s at
10 Hz) runs the policy ``control_dt / 0.02`` times on the newest depth frame,
integrating its acceleration into a velocity reference held within ``leash_mps`` of
the measured velocity and capped at the class speed. The reference is rotated into
the body frame; yaw rate is ``yaw_gain`` x the heading error, capped at the class's
yaw rate. Descent is limited so the aircraft can stop by ``altitude_floor_m``: the
descent speed is at most one from which ArduCopter's fitted vertical response (lag
``descent_tau_s``, acceleration ``descent_decel_mps2``, jerk ``descent_jerk_mps3``: 0.2 s,
1.0 m/s^2, 2.0 m/s^3), starting in the worst case still accelerating downward at full
rate, stops within the height left above the floor. A plain "no descent below the floor"
overshot it by about 0.8 m in SITL and touched the ground. ArduPilotActuator
applies its own speed, yaw-rate and altitude limits on top.

Align first. depthnav's episodes always start facing the goal (spawn heading = goal
bearing + N(0, 0.2 rad)), so its camera always looks where it is about to fly. At the
start of each goal the wrapper therefore hovers and turns toward the goal until the
heading error is under ``align_first_rad`` (0.35 rad), then starts the policy. Without
this, a vehicle facing away flies toward the goal while looking elsewhere (see RESULTS:
dn_noalign). ``align_first_rad: null`` turns it off.

Camera. Needs a FORWARD-facing metric depth camera. The aircraft's D435i points
down today, so flying this needs a remount or a second camera (a hardware decision).
The source is chosen by RealSense serial in the mission's ``sensor`` section; any
intrinsics and a mount pitch are resampled to depthnav's camera here.

Python 3.8 (JetPack 5): numpy + onnxruntime only.
"""
from __future__ import annotations

import functools
import math
from pathlib import Path
from typing import Callable, Optional

import numpy as np

# depthnav's camera and control constants (depthnav @28017c9: scene_manager.py hfov
# default 89, sensor resolution [72, 128], dynamics ctrl_dt 0.02, navigation_env Kp 1.5).
DN_H, DN_W = 72, 128
DN_HFOV = math.radians(89.0)
DN_FX = (DN_W / 2.0) / math.tan(DN_HFOV / 2.0)
DN_FY = DN_FX
DN_CX, DN_CY = DN_W / 2.0, DN_H / 2.0
DN_VFOV = 2.0 * math.atan(DN_CY / DN_FY)
DN_CTRL_DT = 0.02
DN_HIDDEN = 192
DN_KP = 1.5
GRAVITY = 9.81
DEFAULT_ONNX = "depthnav_small_yaw.onnx"
# small_yaw fine-tuned on a multirotor response model (ArduCopter SITL fit; see
# drone/sim/results/depthnav/FINETUNE.md). Placed by setup_models.py --depthnav-onnx ... --name.
MR_ONNX = "depthnav_small_yaw_mr.onnx"


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------- depth
def resample_depth(depth_m: np.ndarray, fx: float, fy: float, ppx: float, ppy: float,
                   mount_pitch_rad: float = 0.0, near: float = 0.05, far: float = 10.0,
                   stride: int = 1) -> np.ndarray:
    """A metric z-depth image from any pinhole camera -> depthnav's 72 x 128 input.

    ``depth_m`` is (H, W) z-depth in metres, 0 or NaN where there is no return.
    ``mount_pitch_rad`` is the source camera's optical-axis pitch from body-forward
    (nose-up positive; -pi/2 looks straight down). The source and depthnav cameras
    are taken to share an optical centre (the few-cm offset is ignored).

    Each depthnav pixel takes the NEAREST return among the source pixels that
    project into it (forward splat, so a thin pole is not lost when downsampling),
    or, where none land, the source pixel along its own centre ray. Pixels with no
    data, nearer than ``near`` or beyond ``far`` read ``far``, as in depthnav.
    """
    d = np.asarray(depth_m, dtype=np.float64)
    if stride > 1:
        d = d[::stride, ::stride]
        fx, fy, ppx, ppy = fx / stride, fy / stride, ppx / stride, ppy / stride
    h, w = d.shape
    r_ts = _rot_x(mount_pitch_rad)      # source camera coords -> depthnav camera coords
    out = np.full((DN_H, DN_W), np.inf)

    # forward splat of every valid source pixel
    valid = np.isfinite(d) & (d > 0)
    vs, us = np.nonzero(valid)
    if vs.size:
        zs = d[vs, us]
        ps = np.stack([(us + 0.5 - ppx) / fx * zs, (vs + 0.5 - ppy) / fy * zs, zs], 1)
        pt = ps @ r_ts.T
        z = pt[:, 2]
        ok = z > 1e-6
        pt, z = pt[ok], z[ok]
        j = np.floor(DN_FX * pt[:, 0] / z + DN_CX).astype(np.int64)
        i = np.floor(DN_FY * pt[:, 1] / z + DN_CY).astype(np.int64)
        inb = (i >= 0) & (i < DN_H) & (j >= 0) & (j < DN_W)
        np.minimum.at(out, (i[inb], j[inb]), z[inb])

    # inverse nearest-neighbour along each depthnav pixel's centre ray (fills gaps)
    jj, ii = np.meshgrid(np.arange(DN_W) + 0.5, np.arange(DN_H) + 0.5)
    rt = np.stack([(jj - DN_CX) / DN_FX, (ii - DN_CY) / DN_FY, np.ones_like(jj)], -1)
    rs = rt @ r_ts            # = (r_ts.T @ r) per pixel: depthnav ray in source coords
    with np.errstate(divide="ignore", invalid="ignore"):
        u = np.floor(fx * rs[..., 0] / rs[..., 2] + ppx).astype(np.int64)
        v = np.floor(fy * rs[..., 1] / rs[..., 2] + ppy).astype(np.int64)
    inb = (rs[..., 2] > 1e-6) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    zsrc = np.full((DN_H, DN_W), np.nan)
    zsrc[inb] = d[v[inb], u[inb]]
    with np.errstate(invalid="ignore", divide="ignore"):
        znn = zsrc / rs[..., 2]
    znn = np.where(np.isfinite(znn) & (znn > 0), znn, np.inf)
    out = np.minimum(out, znn)

    out[~np.isfinite(out) | (out < near) | (out > far)] = far
    return out.astype(np.float32)


def frame_to_metric(frame) -> np.ndarray:
    """A DepthFrame (raw units * scale_m, 0 = no return) -> metres, NaN = no return."""
    d = np.asarray(frame.depth).astype(np.float64) * float(frame.scale_m)
    d[~(d > 0)] = np.nan
    return d


# --------------------------------------------------------------------------- attitude
def attitude_from_thrust(thrust_w: np.ndarray, yaw: float) -> np.ndarray:
    """depthnav's body attitude: z along the thrust, x as close to ``yaw`` as z allows
    (dynamics._calc_orientation). Returns R_wb (columns = body axes in world)."""
    z = np.asarray(thrust_w, dtype=np.float64)
    n = float(np.linalg.norm(z))
    z = np.array([0.0, 0.0, 1.0]) if n < 1e-5 else z / n
    heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    y = np.cross(z, heading)
    if np.linalg.norm(y) < 1e-6:
        heading = heading + np.array([1e-4, 0.0, -1e-4])
        y = np.cross(z, heading)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return np.stack([x, y, z], 1)


def quat_wxyz(r: np.ndarray) -> np.ndarray:
    """Rotation matrix -> unit quaternion [w, x, y, z] with w >= 0 (depthnav's sign)."""
    m = r
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.asarray(q, dtype=np.float64)
    q /= np.linalg.norm(q)
    return -q if q[0] < 0 else q


# --------------------------------------------------------------------------- policy
class DepthnavPolicy:
    """The exported ONNX, one recurrent step at a time (onnxruntime, CPU)."""

    def __init__(self, onnx_path, threads: int = 1):
        import onnxruntime as ort
        path = Path(onnx_path)
        if not path.exists():
            raise FileNotFoundError(f"depthnav ONNX not found at {path} "
                                    f"(place it with drone/models/setup_models.py --depthnav-onnx)")
        so = ort.SessionOptions()
        so.intra_op_num_threads = int(threads)
        so.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), sess_options=so,
                                            providers=["CPUExecutionProvider"])
        names = [i.name for i in self.session.get_inputs()]
        if names != ["depth", "state", "target", "h_in"]:
            raise ValueError(f"{path} is not a depthnav export (inputs {names})")
        self.h = np.zeros((1, DN_HIDDEN), np.float32)

    def reset(self) -> None:
        self.h = np.zeros((1, DN_HIDDEN), np.float32)

    def step(self, depth: np.ndarray, state: np.ndarray, target: np.ndarray) -> np.ndarray:
        a, self.h = self.session.run(None, {
            "depth": np.asarray(depth, np.float32).reshape(1, 1, DN_H, DN_W),
            "state": np.asarray(state, np.float32).reshape(1, 7),
            "target": np.asarray(target, np.float32).reshape(1, 4),
            "h_in": self.h})
        return a[0].astype(np.float64)


def default_onnx_path() -> Path:
    """drone/models/<DEFAULT_ONNX> in the repo; ~/drone-api/models/ on the aircraft."""
    here = Path(__file__).resolve().parent
    for p in (here.parent / "models" / DEFAULT_ONNX, here / "models" / DEFAULT_ONNX):
        if p.exists():
            return p
    return here.parent / "models" / DEFAULT_ONNX


@functools.lru_cache(maxsize=8)
def _stopping_table(a_max: float, j_max: float, tau: float, dt: float = 0.01,
                    v_top: float = 5.0):
    """Stopping distance of the fitted vertical response (zero setpoint, lag tau, accel
    and jerk limits) from each descent speed, starting at full downward acceleration.
    Returns (speeds, distances), both increasing."""
    speeds = np.linspace(0.0, v_top, 101)
    dists = []
    for v0 in speeds:
        v, a, d = -v0, -a_max, 0.0
        for _ in range(int(30.0 / dt)):
            if v >= 0.0 and a >= 0.0:
                break
            a += float(np.clip((0.0 - v) / tau - a, -j_max * dt, j_max * dt))
            a = float(np.clip(a, -a_max, a_max))
            v += a * dt
            d += max(0.0, -v) * dt
        dists.append(d)
    return speeds, np.maximum.accumulate(np.asarray(dists))


class DepthnavController:
    """``l5_core.Controller``-shaped: ``ctl(agent, obs) -> [vx, vy, vz, yaw_rate]``
    (body fwd/left/up, m/s; ENU yaw rate, rad/s), for a HOLONOMIC_3D class.

    It reads the depth IMAGE itself through ``frame_source`` (the same non-blocking
    DepthFrame source DepthScanSensor uses); ``obs`` is not used for obstacles. On
    a missing or stale frame it commands a hover (zero velocity, zero yaw rate).
    A new goal (or ``reset()``) starts a new depthnav episode: zero hidden state and a
    START frame facing the goal.

    ``image_fn``, when given, replaces ``frame_source`` + resampling with a callable
    returning depthnav's 72 x 128 metric image directly (simulation harnesses).

    It holds its own altitude floor (``altitude_floor_m``) and flies low on purpose to
    pass under obstacles, so ``owns_altitude_floor`` tells OnboardL5Runtime to turn the
    smart layer's low-altitude climb guard off for this vehicle.
    """

    owns_altitude_floor = True

    def __init__(self, onnx_path=None, frame_source: Optional[Callable] = None,
                 control_dt: float = 0.1, target_speed_mps: Optional[float] = None,
                 mount_pitch_deg: float = 0.0, near_m: float = 0.05, far_m: float = 10.0,
                 max_frame_age_s: float = 0.5, leash_mps: float = 1.0, yaw_gain: float = 4.0,
                 altitude_floor_m: float = 0.8, descent_decel_mps2: Optional[float] = 1.0,
                 descent_jerk_mps3: float = 2.0, descent_tau_s: float = 0.2,
                 threads: int = 1,
                 align_first_rad: Optional[float] = 0.35,
                 image_fn: Optional[Callable[[], Optional[np.ndarray]]] = None,
                 clock: Optional[Callable[[], float]] = None, policy=None):
        import time
        self.policy = policy if policy is not None else \
            DepthnavPolicy(onnx_path or default_onnx_path(), threads=threads)
        self.frame_source = frame_source
        self.image_fn = image_fn
        if frame_source is None and image_fn is None:
            raise ValueError("DepthnavController needs a frame_source or an image_fn")
        self.control_dt = float(control_dt)
        self.n_sub = max(1, int(round(self.control_dt / DN_CTRL_DT)))
        self.target_speed = target_speed_mps
        self.mount_pitch = math.radians(mount_pitch_deg)
        self.near, self.far = float(near_m), float(far_m)
        self.max_frame_age_s = float(max_frame_age_s)
        self.leash = float(leash_mps)
        self.yaw_gain = float(yaw_gain)
        self.altitude_floor_m = altitude_floor_m
        self.descent_decel = descent_decel_mps2
        self._stop_v, self._stop_d = (None, None) if descent_decel_mps2 is None else \
            _stopping_table(descent_decel_mps2, descent_jerk_mps3, descent_tau_s)
        self.align_first_rad = align_first_rad
        self.clock = clock or time.monotonic
        self._goal = None
        self.last_image: Optional[np.ndarray] = None
        self.last_thrust_w = np.array([0.0, 0.0, GRAVITY])
        self.last_yaw_cmd: Optional[float] = None
        self.reset()

    # ------------------------------------------------------------------ episode
    def reset(self) -> None:
        self.policy.reset()
        self._psi0 = None                       # START frame heading (ENU rad)
        self._v_ref = None
        self._aligning = self.align_first_rad is not None
        self.last_thrust_w = np.array([0.0, 0.0, GRAVITY])
        self.last_yaw_cmd = None

    def _start_episode(self, pos: np.ndarray, goal: np.ndarray, yaw: float, vel: np.ndarray):
        self.reset()
        d = goal - pos
        self._psi0 = math.atan2(d[1], d[0]) if math.hypot(d[0], d[1]) > 1e-3 else yaw
        self._v_ref = vel.copy()

    def image(self) -> Optional[np.ndarray]:
        """depthnav's 72 x 128 input from the newest frame, or None if none/stale."""
        if self.image_fn is not None:
            img = self.image_fn()
            return None if img is None else np.asarray(img, np.float32)
        try:
            frame = self.frame_source()
        except Exception:
            frame = None
        if frame is None or self.clock() - float(frame.stamp) > self.max_frame_age_s:
            return None
        return resample_depth(frame_to_metric(frame), frame.fx, frame.fy, frame.ppx, frame.ppy,
                              mount_pitch_rad=self.mount_pitch, near=self.near, far=self.far)

    def max_descent_mps(self, alt_m: float) -> float:
        """Fastest descent (m/s, >= 0) from which the aircraft still stops at the floor
        (see the module docstring). Without a deceleration it is the old rule: no descent
        below the floor, any descent above it."""
        h = alt_m - float(self.altitude_floor_m)
        if h <= 0.0:
            return 0.0
        if self._stop_v is None:
            return float("inf")
        return float(np.interp(h, self._stop_d, self._stop_v))

    # ------------------------------------------------------------------ control
    def __call__(self, agent, obs) -> np.ndarray:
        vc = agent.vclass
        if agent.goal is None:
            self._goal = None
            self.reset()
            return np.zeros(4, dtype=np.float32)
        pos = np.asarray(agent.pos, dtype=np.float64).reshape(3)
        goal = np.asarray(agent.goal, dtype=np.float64).reshape(3)
        vel = np.asarray(agent.vel, dtype=np.float64).reshape(3)
        yaw = float(agent.yaw)
        if self._goal is None or float(np.linalg.norm(goal - self._goal)) > 1e-3:
            self._goal = goal.copy()
            self._start_episode(pos, goal, yaw, vel)

        if self._aligning:                   # hover and turn to face the goal first
            d = goal - pos
            err = _wrap(math.atan2(d[1], d[0]) - yaw) if math.hypot(d[0], d[1]) > 1e-3 else 0.0
            if abs(err) > self.align_first_rad:
                self._v_ref = vel.copy()
                rate = float(np.clip(self.yaw_gain * err, -vc.max_yaw_rate_radps,
                                     vc.max_yaw_rate_radps))
                return np.array([0.0, 0.0, 0.0, rate], dtype=np.float32)
            self._start_episode(pos, goal, yaw, vel)   # fresh episode from the aligned pose
            self._aligning = False

        img = self.image()
        self.last_image = img
        if img is None:                      # blind: hover, keep the episode
            self._v_ref = vel.copy()
            return np.zeros(4, dtype=np.float32)

        vmax = float(vc.max_speed_mps)
        tspeed = float(self.target_speed if self.target_speed is not None else vmax)
        r_ws = _rot_z(self._psi0)
        r_sw = r_ws.T
        # velocity reference, kept within the leash of what the vehicle is really doing
        dv = self._v_ref - vel
        n = float(np.linalg.norm(dv))
        if n > self.leash:
            self._v_ref = vel + dv * (self.leash / n)
        v_ref0 = self._v_ref.copy()
        dt = self.control_dt / self.n_sub
        yaw_cmd_s = 0.0
        for k in range(self.n_sub):
            v_est = vel + (self._v_ref - v_ref0)          # measured, propagated within the tick
            p_est = pos + v_est * (k * dt)
            r_wb = attitude_from_thrust(self.last_thrust_w, yaw)
            state = np.concatenate([quat_wxyz(r_sw @ r_wb), r_sw @ v_est])
            tvec = goal - p_est
            dist = float(np.linalg.norm(tvec))
            tv = DN_KP * tvec
            tn = float(np.linalg.norm(tv))
            if tn > tspeed:
                tv *= tspeed / tn
            target = np.concatenate([r_sw @ tv, [1.0 / max(dist, 0.5)]])
            act = self.policy.step(img, state, target)
            thrust_w = r_ws @ act[:3]
            self.last_thrust_w = thrust_w
            acc = thrust_w + np.array([0.0, 0.0, -GRAVITY])
            self._v_ref = self._v_ref + acc * dt
            s = float(np.linalg.norm(self._v_ref))
            if s > vmax:
                self._v_ref *= vmax / s
            yaw_cmd_s = float(act[3])

        yaw_cmd = _wrap(self._psi0 + yaw_cmd_s)
        self.last_yaw_cmd = yaw_cmd
        c, s_ = math.cos(-yaw), math.sin(-yaw)
        vw = self._v_ref
        vb = np.array([c * vw[0] - s_ * vw[1], s_ * vw[0] + c * vw[1], vw[2]])
        if self.altitude_floor_m is not None and vb[2] < 0:
            vb[2] = max(vb[2], -self.max_descent_mps(float(pos[2])))
        rate = float(np.clip(self.yaw_gain * _wrap(yaw_cmd - yaw),
                             -vc.max_yaw_rate_radps, vc.max_yaw_rate_radps))
        return np.array([vb[0], vb[1], vb[2], rate], dtype=np.float32)


def build_controller(spec: Optional[dict], frame_source: Optional[Callable] = None,
                     control_dt: float = 0.1, mount_pitch_deg: float = 0.0, base_dir=None):
    """config -> controller. ``spec`` is ``autonomy_fallback.controller``:
    ``None`` / ``{type: potential_field}`` -> l5_core.reactive_goto_controller() (default);
    ``{type: depthnav, onnx: PATH, target_speed_mps, near_m, far_m, leash_mps,
    yaw_gain, altitude_floor_m, descent_decel_mps2, descent_jerk_mps3, descent_tau_s, threads,
    align_first_rad}`` -> DepthnavController."""
    spec = dict(spec or {})
    kind = str(spec.get("type", "potential_field")).lower()
    if kind in ("potential_field", "reactive", "default"):
        try:
            from .l5_core import reactive_goto_controller
        except ImportError:  # pragma: no cover - device flat-install path
            from l5_core import reactive_goto_controller
        return reactive_goto_controller()
    if kind != "depthnav":
        raise ValueError(f"controller.type must be potential_field or depthnav, not {kind!r}")
    onnx = spec.get("onnx")
    if onnx and base_dir is not None and not Path(onnx).is_absolute():
        onnx = str(Path(base_dir) / onnx)
    kw = {k: spec[k] for k in ("target_speed_mps", "near_m", "far_m", "leash_mps", "yaw_gain",
                               "altitude_floor_m", "descent_decel_mps2", "descent_jerk_mps3",
                               "descent_tau_s",
                               "threads", "max_frame_age_s",
                               "align_first_rad") if k in spec}
    return DepthnavController(onnx_path=onnx, frame_source=frame_source, control_dt=control_dt,
                              mount_pitch_deg=mount_pitch_deg, **kw)
