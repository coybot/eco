"""Single-camera obstacle warning from looming: something you are flying at grows
in the image, and how fast it grows gives the time to contact without knowing
its distance or size (tau = dt / (scale - 1)).

For a vehicle with only an ordinary camera. It is weaker than a depth camera or
lidar, and the limits are worth saying plainly:
  * it sees only what the vehicle is closing on (a wall beside a street does
    not grow, so it is not reported, which is also what we want);
  * it needs texture: a blank wall or the sky gives no features;
  * thin things (wires, branches) give too few features to measure;
  * it gives time, not distance; distance = time x closing speed.

How: features are tracked between frames (Shi-Tomasi corners, pyramidal
Lucas-Kanade); in each cell of a grid over the image, the spread of the tracked
points about their centre is compared between frames. The median ratio is the
cell's scale change; scale > 1 means it is getting closer.

LoomingSensor wraps a detector as an avoid.RangeSensor: cells about to be hit
become ranges (time x speed) in their directions, everything else is unknown.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

try:
    import cv2
except ImportError:            # coybot images that run without OpenCV
    cv2 = None


@dataclass
class Cell:
    row: int
    col: int
    scale: float              # > 1: closing
    tau_s: float              # time to contact (inf if not closing)
    points: int


@dataclass
class LoomResult:
    t: float
    cells: List[Cell] = field(default_factory=list)
    danger: bool = False      # something ahead will be reached within warn_s
    min_tau_s: float = math.inf
    az_deg: Optional[float] = None    # camera-relative direction of the nearest (CCW +)
    el_deg: Optional[float] = None


class LoomingDetector:
    """update(gray, t) per frame; returns a LoomResult (None for the first frame)."""

    def __init__(self, hfov_deg: float = 70.0, vfov_deg: float = 50.0, grid=(3, 3),
                 warn_s: float = 3.0, max_corners: int = 400, min_points: int = 6,
                 work_width: int = 320):
        if cv2 is None:
            raise RuntimeError("looming needs OpenCV (cv2)")
        self.hfov, self.vfov = float(hfov_deg), float(vfov_deg)
        self.grid = grid
        self.warn_s = float(warn_s)
        self.max_corners = max_corners
        self.min_points = min_points
        self.work_width = work_width
        self._prev = None
        self._t = None

    def _prep(self, img):
        g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if g.shape[1] > self.work_width:
            s = self.work_width / g.shape[1]
            g = cv2.resize(g, (self.work_width, int(round(g.shape[0] * s))), interpolation=cv2.INTER_AREA)
        return g

    def update(self, img, t: float) -> Optional[LoomResult]:
        g = self._prep(img)
        prev, tp = self._prev, self._t
        self._prev, self._t = g, float(t)
        if prev is None or t <= tp:
            return None
        dt = float(t) - tp
        res = LoomResult(t=float(t))
        # Corners per cell, each with its own quality bar: a sharp far-off scene
        # must not crowd out the blurrier, nearer thing that matters.
        h, w = g.shape
        rows, cols = self.grid
        found = []
        for r in range(rows):
            for c in range(cols):
                mask = np.zeros_like(prev)
                mask[int(h * r / rows):int(h * (r + 1) / rows), int(w * c / cols):int(w * (c + 1) / cols)] = 255
                q = cv2.goodFeaturesToTrack(prev, max(8, self.max_corners // (rows * cols)), 0.01, 5, mask=mask)
                if q is not None:
                    found.append(q)
        if not found:
            return res
        p0 = np.concatenate(found).astype(np.float32)
        if len(p0) < self.min_points:
            return res
        p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=3)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, winSize=(21, 21), maxLevel=3)
        ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm((back - p0).reshape(-1, 2), axis=1) < 1.0)
        a, b = p0.reshape(-1, 2)[ok], p1.reshape(-1, 2)[ok]
        for r in range(rows):
            for c in range(cols):
                x0, x1 = w * c / cols, w * (c + 1) / cols
                y0, y1 = h * r / rows, h * (r + 1) / rows
                m = (a[:, 0] >= x0) & (a[:, 0] < x1) & (a[:, 1] >= y0) & (a[:, 1] < y1)
                if m.sum() < self.min_points:
                    continue
                pa, pb = a[m], b[m]
                da = np.linalg.norm(pa - pa.mean(axis=0), axis=1)
                db = np.linalg.norm(pb - pb.mean(axis=0), axis=1)
                keep = da > 3.0
                if keep.sum() < self.min_points:
                    continue
                s = float(np.median(db[keep] / da[keep]))
                tau = dt / (s - 1.0) if s > 1.0 + 1e-4 else math.inf
                res.cells.append(Cell(r, c, s, tau, int(keep.sum())))
        if res.cells:
            near = min(res.cells, key=lambda k: k.tau_s)
            res.min_tau_s = near.tau_s
            res.danger = near.tau_s < self.warn_s
            res.az_deg = -((near.col + 0.5) / cols - 0.5) * self.hfov
            res.el_deg = -((near.row + 0.5) / rows - 0.5) * self.vfov
        return res


class LoomingSensor:
    """avoid.RangeSensor from a forward camera: cells closing within `warn_s`
    become ranges tau x closing speed along their directions; the rest is unknown
    (NaN). frame_fn() -> (image, t) gives the latest camera frame."""

    def __init__(self, frame_fn, detector: Optional[LoomingDetector] = None, mount_az_deg: float = 0.0):
        self.frame_fn = frame_fn
        self.det = detector or LoomingDetector()
        self.mount_az = mount_az_deg
        self._last_pose: Optional[Tuple[np.ndarray, float]] = None

    def scan(self, pose, az_deg, el_deg, max_range):
        fr = self.frame_fn()
        if fr is None:
            return None
        img, t = fr
        res = self.det.update(img, t)
        p = np.asarray(pose[:3], float)
        speed = None
        if self._last_pose is not None and t > self._last_pose[1]:
            speed = float(np.linalg.norm(p - self._last_pose[0]) / (t - self._last_pose[1]))
        self._last_pose = (p, t)
        out = np.full((len(el_deg), len(az_deg)), np.nan)
        if res is None or not res.cells or not speed or speed < 0.3:
            return out
        heading_enu = 90.0 - math.degrees(pose[3]) if len(pose) > 3 else 90.0
        rows, cols = self.det.grid
        for cell in res.cells:
            if cell.tau_s > self.det.warn_s:
                continue
            rng = min(max_range, cell.tau_s * speed)
            caz = heading_enu + self.mount_az - ((cell.col + 0.5) / cols - 0.5) * self.det.hfov
            cel = -((cell.row + 0.5) / rows - 0.5) * self.det.vfov
            half_az, half_el = self.det.hfov / cols / 2, self.det.vfov / rows / 2
            for j, a in enumerate(az_deg):
                if abs((a - caz + 180) % 360 - 180) <= half_az:
                    for i, e in enumerate(el_deg):
                        if abs(e - cel) <= half_el:
                            out[i, j] = rng if not np.isfinite(out[i, j]) else min(out[i, j], rng)
        return out
