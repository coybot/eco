"""3D obstacle world + analytic depth-grid ray-casting for BC data generation.

Obstacles are arbitrary axis-aligned rectangular prisms (3D AABBs) placed at varying altitude,
so the policy must find a path in 3D — over, under, or around. `depth_grid` ray-casts the
DEPTH_RAYS forward directions (a DEPTH_ROWS x DEPTH_COLS camera grid) and returns ranges; the
Isaac eval samples the identical grid from a rendered depth image, so train and deploy match.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

try:
    from .contract import RAY_DIRS, DEPTH_MAX, DEPTH_RAYS
except ImportError:
    from contract import RAY_DIRS, DEPTH_MAX, DEPTH_RAYS


@dataclass
class Box3D:
    cx: float
    cy: float
    cz: float
    hx: float
    hy: float
    hz: float

    @property
    def lo(self):
        return (self.cx - self.hx, self.cy - self.hy, self.cz - self.hz)

    @property
    def hi(self):
        return (self.cx + self.hx, self.cy + self.hy, self.cz + self.hz)


def _ray_box_3d(o, d, box):
    """Distance along unit ray `d` from origin `o` to a 3D AABB, or inf if no forward hit."""
    tmin, tmax = -math.inf, math.inf
    lo, hi = box.lo, box.hi
    for i in range(3):
        if abs(d[i]) < 1e-9:
            if o[i] < lo[i] or o[i] > hi[i]:
                return math.inf
        else:
            t1 = (lo[i] - o[i]) / d[i]
            t2 = (hi[i] - o[i]) / d[i]
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return math.inf
    if tmax < 0:
        return math.inf
    return tmin if tmin >= 0 else 0.0


_RAY = np.asarray(RAY_DIRS, dtype=np.float64)   # (R,3) body fwd/left/up


def depth_grid(x, y, z, yaw, boxes, max_range=DEPTH_MAX, noise_std=0.0, rng=None):
    """Cast all DEPTH_RAYS from pose (x,y,z,yaw); return clipped ranges (DEPTH_RAYS,) m.

    Vectorized over rays x boxes. Body is level (only yaw rotates the camera); RAY_DIRS are
    body-frame (fwd, left, up) — rotate fwd/left by yaw into world, up stays world-up.
    """
    if not boxes:
        out = np.full(DEPTH_RAYS, max_range, dtype=np.float32)
        if noise_std > 0 and rng is not None:
            out = np.clip(out + rng.normal(0.0, noise_std, DEPTH_RAYS), 0.0, max_range).astype(np.float32)
        return out
    c, s = math.cos(yaw), math.sin(yaw)
    bf, bl, bu = _RAY[:, 0], _RAY[:, 1], _RAY[:, 2]
    d = np.stack([c * bf - s * bl, s * bf + c * bl, bu], axis=1)   # (R,3) world dirs
    o = np.array([x, y, z], dtype=np.float64)
    lo = np.array([b.lo for b in boxes], dtype=np.float64)        # (K,3)
    hi = np.array([b.hi for b in boxes], dtype=np.float64)
    eps = 1e-9
    dd = np.where(np.abs(d) < eps, eps, d)                        # (R,3)
    # t-intervals per axis: (R,1,3) over boxes (1,K,3)
    t1 = (lo[None, :, :] - o[None, None, :]) / dd[:, None, :]     # (R,K,3)
    t2 = (hi[None, :, :] - o[None, None, :]) / dd[:, None, :]
    tmn = np.minimum(t1, t2)
    tmx = np.maximum(t1, t2)
    par = np.abs(d)[:, None, :] < eps
    inside = (o[None, None, :] >= lo[None, :, :]) & (o[None, None, :] <= hi[None, :, :])
    big = 1e9
    tmn = np.where(par, np.where(inside, -big, big), tmn)
    tmx = np.where(par, np.where(inside, big, -big), tmx)
    tmin = tmn.max(axis=2)                                        # (R,K)
    tmax = tmx.min(axis=2)
    hit = (tmax >= tmin) & (tmax >= 0)
    tcand = np.where(tmin >= 0, tmin, 0.0)
    dist = np.where(hit, tcand, max_range).min(axis=1)            # (R,)
    if noise_std > 0 and rng is not None:
        dist = dist + rng.normal(0.0, noise_std, DEPTH_RAYS)
    return np.clip(dist, 0.0, max_range).astype(np.float32)


def window_prisms(cx, cy_open=0.0, cz_open=2.0, ohy=0.8, ohz=0.7, span=8.0, tall=3.0, hx=0.5):
    """4 prisms forming a full-corridor wall at x=cx with a rectangular opening to fly through.

    Opening: y in [cy_open-ohy, cy_open+ohy], z in [cz_open-ohz, cz_open+ohz]. Jambs span the
    whole corridor (+-span) and tall enough that going over/around isn't viable — only the hole.
    """
    yl_hi = cy_open - ohy
    yr_lo = cy_open + ohy
    left = Box3D(cx, (-span + yl_hi) / 2, cz_open, hx, (yl_hi + span) / 2, tall)
    right = Box3D(cx, (yr_lo + span) / 2, cz_open, hx, (span - yr_lo) / 2, tall)
    sill = Box3D(cx, cy_open, (cz_open - ohz) / 2, hx, ohy, (cz_open - ohz) / 2)
    lintel = Box3D(cx, cy_open, cz_open + ohz + tall / 2, hx, ohy, tall / 2)
    return [left, right, sill, lintel]


def min_dist_to_boxes(x, y, z, boxes):
    """Nearest distance from (x,y,z) to any prism surface (0 if inside one)."""
    best = math.inf
    for b in boxes:
        ddx = max(abs(x - b.cx) - b.hx, 0.0)
        ddy = max(abs(y - b.cy) - b.hy, 0.0)
        ddz = max(abs(z - b.cz) - b.hz, 0.0)
        best = min(best, math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz))
    return best


# --------------------------------------------------------------------------- depth images
# Camera optical frame (x right, y down, z forward) -> body FLU (x fwd, y left, z up).
_CAM_TO_BODY = np.array([[0.0, 0.0, 1.0],
                         [-1.0, 0.0, 0.0],
                         [0.0, -1.0, 0.0]])

# A D435i depth stream at its full 87 x 58 deg FOV (848 x 480), rendered at a quarter
# of that resolution: 212 x 120, square pixels, so ~87 x 56.5 deg.
D435I_W, D435I_H = 212, 120
D435I_FX = (D435I_W / 2.0) / math.tan(math.radians(87.0) / 2.0)


def body_rotation(yaw, pitch=0.0, roll=0.0):
    """R_wb for ENU world / FLU body: Rz(yaw) @ Ry(-pitch) @ Rx(roll) (pitch nose-up +)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(-pitch), math.sin(-pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def depth_image(pos, r_wb, boxes, width=D435I_W, height=D435I_H, fx=D435I_FX, fy=None,
                cx=None, cy=None, mount_pitch=0.0, max_range=DEPTH_MAX, ground_z=0.0,
                noise_std=0.0, noise_k=0.0, dropout=0.0, rng=None):
    """Ray-cast a pinhole depth IMAGE: planar z-depth (H, W) float32 metres, 0 = no return.

    ``pos`` world ENU (3,), ``r_wb`` body->world rotation (see body_rotation), camera
    looking along body-forward pitched by ``mount_pitch`` rad (nose-up +; -pi/2 = down).
    Obstacles are the AABBs plus an infinite ground plane at ``ground_z`` (None: no
    ground). Hits farther than ``max_range`` along the ray are no return, as are rays
    that hit nothing. Noise, when ``rng`` is given: Gaussian with std
    ``noise_std + noise_k * z**2`` (stereo error grows with z^2), and a ``dropout``
    fraction of pixels set to 0 (no return).
    """
    fy = fx if fy is None else fy
    cx = width / 2.0 if cx is None else cx
    cy = height / 2.0 if cy is None else cy
    u = (np.arange(width) + 0.5 - cx) / fx
    v = (np.arange(height) + 0.5 - cy) / fy
    uu, vv = np.meshgrid(u, v)
    dc = np.stack([uu.ravel(), vv.ravel(), np.ones(uu.size)], 1)     # cam dirs, z = 1
    cp, sp = math.cos(mount_pitch), math.sin(mount_pitch)
    r_mount = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]])  # about body left
    r_wc = np.asarray(r_wb, dtype=np.float64) @ r_mount @ _CAM_TO_BODY
    # world dirs (t along them = z-depth); written out, not dc @ r_wc.T, which trips
    # spurious FP warnings in some numpy/BLAS builds
    d = dc[:, 0:1] * r_wc[:, 0] + dc[:, 1:2] * r_wc[:, 1] + dc[:, 2:3] * r_wc[:, 2]
    o = np.asarray(pos, dtype=np.float64).reshape(3)
    t = np.full(d.shape[0], np.inf)
    if boxes:
        lo = np.array([b.lo for b in boxes], dtype=np.float64)
        hi = np.array([b.hi for b in boxes], dtype=np.float64)
        eps = 1e-12
        dd = np.where(np.abs(d) < eps, eps, d)
        inv = 1.0 / dd
        for k in range(len(boxes)):
            t1 = (lo[k] - o) * inv
            t2 = (hi[k] - o) * inv
            tmn = np.minimum(t1, t2).max(axis=1)
            tmx = np.maximum(t1, t2).min(axis=1)
            hit = (tmx >= tmn) & (tmx >= 0)
            tk = np.where(hit, np.maximum(tmn, 0.0), np.inf)
            t = np.minimum(t, tk)
    if ground_z is not None:
        with np.errstate(divide="ignore", invalid="ignore"):
            tg = (ground_z - o[2]) / d[:, 2]
        t = np.minimum(t, np.where((d[:, 2] < 0) & (tg >= 0), tg, np.inf))
    rng_len = t * np.linalg.norm(d, axis=1)
    z = np.where(np.isfinite(t) & (rng_len <= max_range), t, 0.0)
    if rng is not None and (noise_std > 0 or noise_k > 0 or dropout > 0):
        hitm = z > 0
        z = np.where(hitm, z + rng.normal(0.0, 1.0, z.size) * (noise_std + noise_k * z * z), 0.0)
        z = np.where(z > 0, z, 0.0)
        if dropout > 0:
            z = np.where(rng.random(z.size) < dropout, 0.0, z)
    return z.reshape(height, width).astype(np.float32)
