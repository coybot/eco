"""Multi-object tracker in the BoT-SORT style, written for this repo.

What it is, and where each part comes from (papers, not code):

- **ByteTrack** association (Zhang et al., "ByteTrack: Multi-Object Tracking by
  Associating Every Detection Box", ECCV 2022): detections are split by score. High-score
  boxes are matched first to every live track; low-score boxes are then matched only to
  the tracks still unmatched, which recovers occluded objects whose score dropped instead
  of throwing those boxes away. New tracks start only from unmatched high-score boxes,
  and are confirmed when they match again on the next frame.
- **BoT-SORT** changes (Aharon et al., "BoT-SORT: Robust Associations Multi-Pedestrian
  Tracking", 2022):
  - the Kalman state is centre x, y, **width and height** (not aspect ratio) and their
    velocities, with process and measurement noise proportional to the box size;
  - **camera-motion compensation**: the global image motion between frames is estimated
    as a 2x3 affine transform, and every track's predicted state and covariance are
    warped by it before association. Here the transform comes from sparse optical flow
    (Shi-Tomasi corners + pyramidal Lucas-Kanade) and a RANSAC fit, as in the paper's
    sparse-flow option. For a camera on an aircraft this matters: the whole scene moves
    whenever the aircraft does.
  - no ReID here (no appearance model); association is IoU, fused with detection score
    in the first stage.

The numbers in `TrackerConfig` defaults are the ones those papers publish (and that
common implementations ship), except the score thresholds, which depend on how a
detector's scores are calibrated and are tuned per detector
(drone/sim/results/detect_track/RESULTS.md).

No code was copied from Ultralytics (AGPL-3.0) or any other implementation. The
original BoT-SORT repository (MIT) was not copied either; its paper was the reference.

Python 3.8 compatible (runs in the aircraft daemon). Needs numpy; cv2 for camera-motion
compensation (without it, compensation is off); scipy for optimal assignment (without
it, a greedy assignment is used).
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

try:
    from scipy.optimize import linear_sum_assignment as _lsa
except Exception:  # scipy is optional on the aircraft
    _lsa = None


# --------------------------------------------------------------------------- config
@dataclass
class TrackerConfig:
    # Score thresholds (tuned per detector; see RESULTS.md).
    track_high_thresh: float = 0.25   # first association stage: boxes at or above this
    track_low_thresh: float = 0.1     # second stage: boxes in [low, high)
    new_track_thresh: float = 0.25    # an unmatched box at or above this starts a track
    # Association gates, as cost = 1 - IoU (fused with score in stage 1).
    match_thresh: float = 0.8         # stage 1: high boxes vs all live tracks
    second_match_thresh: float = 0.5  # stage 2: low boxes vs still-unmatched tracked tracks
    unconfirmed_match_thresh: float = 0.7  # new (one-frame) tracks vs leftover high boxes
    fuse_score: bool = True
    track_buffer: int = 30            # frames a lost track is kept (at 30 fps)
    frame_rate: float = 30.0
    duplicate_iou: float = 0.85       # a tracked and a lost track this close are one object
    # Camera-motion compensation.
    cmc: str = "sparse_flow"          # "sparse_flow" | "none"
    cmc_downscale: int = 2
    # Kalman noise, relative to box size (BoT-SORT paper).
    std_weight_position: float = 1.0 / 20
    std_weight_velocity: float = 1.0 / 160

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> "TrackerConfig":
        d = dict(d or {})
        known = {k: d[k] for k in cls.__dataclass_fields__ if k in d}
        return cls(**known)


# --------------------------------------------------------------------------- Kalman
class KalmanXYWH:
    """Constant-velocity Kalman filter on (cx, cy, w, h, vcx, vcy, vw, vh).

    Noise standard deviations scale with the box's width (x terms) and height (y terms),
    so a large near object and a small far one get comparable relative uncertainty.
    """

    def __init__(self, std_pos: float, std_vel: float, dt: float = 1.0):
        self.std_pos, self.std_vel = std_pos, std_vel
        self.F = np.eye(8)
        for i in range(4):
            self.F[i, 4 + i] = dt
        self.H = np.eye(4, 8)

    def _wh4(self, w: float, h: float) -> np.ndarray:
        return np.array([w, h, w, h], dtype=float)

    def initiate(self, z: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        mean = np.r_[z, np.zeros(4)]
        wh = self._wh4(z[2], z[3])
        std = np.r_[2 * self.std_pos * wh, 10 * self.std_vel * wh]
        return mean, np.diag(np.square(std))

    def predict(self, mean: np.ndarray, cov: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        wh = self._wh4(mean[2], mean[3])
        Q = np.diag(np.square(np.r_[self.std_pos * wh, self.std_vel * wh]))
        return self.F @ mean, self.F @ cov @ self.F.T + Q

    def update(self, mean: np.ndarray, cov: np.ndarray, z: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        R = np.diag(np.square(self.std_pos * self._wh4(mean[2], mean[3])))
        S = self.H @ cov @ self.H.T + R
        K = np.linalg.solve(S, (cov @ self.H.T).T).T   # cov H^T S^-1, S symmetric
        mean = mean + K @ (z - self.H @ mean)
        cov = cov - K @ S @ K.T
        return mean, cov


# --------------------------------------------------------------------------- geometry
def xyxy_to_xywh(b: np.ndarray) -> np.ndarray:
    """(x1, y1, x2, y2) -> (cx, cy, w, h); works on (4,) or (N, 4)."""
    b = np.asarray(b, dtype=float)
    return np.stack([(b[..., 0] + b[..., 2]) / 2, (b[..., 1] + b[..., 3]) / 2,
                     b[..., 2] - b[..., 0], b[..., 3] - b[..., 1]], -1)


def xywh_to_xyxy(b: np.ndarray) -> np.ndarray:
    b = np.asarray(b, dtype=float)
    return np.stack([b[..., 0] - b[..., 2] / 2, b[..., 1] - b[..., 3] / 2,
                     b[..., 0] + b[..., 2] / 2, b[..., 1] + b[..., 3] / 2], -1)


def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Pairwise IoU of xyxy boxes, (N, 4) x (M, 4) -> (N, M)."""
    a = np.asarray(a, dtype=float).reshape(-1, 4)
    b = np.asarray(b, dtype=float).reshape(-1, 4)
    if not len(a) or not len(b):
        return np.zeros((len(a), len(b)))
    ix = np.clip(np.minimum(a[:, None, 2], b[None, :, 2]) - np.maximum(a[:, None, 0], b[None, :, 0]), 0, None)
    iy = np.clip(np.minimum(a[:, None, 3], b[None, :, 3]) - np.maximum(a[:, None, 1], b[None, :, 1]), 0, None)
    inter = ix * iy
    area_a = np.clip(a[:, 2] - a[:, 0], 0, None) * np.clip(a[:, 3] - a[:, 1], 0, None)
    area_b = np.clip(b[:, 2] - b[:, 0], 0, None) * np.clip(b[:, 3] - b[:, 1], 0, None)
    union = area_a[:, None] + area_b[None, :] - inter
    return np.where(union > 0, inter / np.maximum(union, 1e-12), 0.0)


def assign(cost: np.ndarray, limit: float) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
    """Minimum-cost assignment where a pair is only allowed if its cost <= limit.

    Solved as a square problem with dummy rows/columns costing limit/2 each, so leaving a
    row and a column both unmatched (limit) beats any pair costing more than limit. That
    is the usual "cost limit" extension of the linear assignment problem.
    Returns (matches, unmatched_rows, unmatched_cols).
    """
    n, m = cost.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    if _lsa is None:
        return _greedy_assign(cost, limit)
    big = 1e6
    ext = np.full((n + m, n + m), big)
    ext[:n, :m] = np.where(cost <= limit, cost, big)
    ext[:n, m:] = np.where(np.eye(n, dtype=bool), limit / 2.0, big)
    ext[n:, :m] = np.where(np.eye(m, dtype=bool), limit / 2.0, big)
    ext[n:, m:] = 0.0
    rows, cols = _lsa(ext)
    matches = [(int(r), int(c)) for r, c in zip(rows, cols) if r < n and c < m and cost[r, c] <= limit]
    mr = {r for r, _ in matches}
    mc = {c for _, c in matches}
    return matches, [r for r in range(n) if r not in mr], [c for c in range(m) if c not in mc]


def _greedy_assign(cost: np.ndarray, limit: float):
    n, m = cost.shape
    pairs = sorted(((cost[r, c], r, c) for r in range(n) for c in range(m) if cost[r, c] <= limit))
    used_r, used_c, matches = set(), set(), []
    for _, r, c in pairs:
        if r in used_r or c in used_c:
            continue
        used_r.add(r)
        used_c.add(c)
        matches.append((r, c))
    return matches, [r for r in range(n) if r not in used_r], [c for c in range(m) if c not in used_c]


# --------------------------------------------------------------------------- CMC
class SparseFlowCMC:
    """Global camera motion between consecutive frames as a 2x3 affine matrix.

    Corners (Shi-Tomasi) in the previous frame are followed into the current one with
    pyramidal Lucas-Kanade; a rotation+uniform-scale+translation affine is fitted with
    RANSAC so that independently moving objects count as outliers. Run on a downscaled
    grey image for speed; the translation is scaled back to full resolution.
    Returns the identity when there is no previous frame or the fit fails.
    """

    def __init__(self, downscale: int = 2):
        self.downscale = max(1, int(downscale))
        self.prev = None
        self.prev_pts = None

    def reset(self) -> None:
        self.prev = None
        self.prev_pts = None

    def apply(self, frame: np.ndarray) -> np.ndarray:
        import cv2
        eye = np.eye(2, 3)
        grey = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY) if frame.ndim == 3 else frame
        if self.downscale > 1:
            grey = cv2.resize(grey, (grey.shape[1] // self.downscale, grey.shape[0] // self.downscale))
        pts = cv2.goodFeaturesToTrack(grey, maxCorners=1000, qualityLevel=0.01, minDistance=1,
                                      blockSize=3, useHarrisDetector=False, k=0.04)
        if self.prev is None or self.prev_pts is None or self.prev.shape != grey.shape:
            self.prev, self.prev_pts = grey, pts
            return eye
        nxt, status, _ = cv2.calcOpticalFlowPyrLK(self.prev, grey, self.prev_pts, None)
        H = eye
        if nxt is not None and status is not None:
            ok = status.reshape(-1).astype(bool)
            p0, p1 = self.prev_pts.reshape(-1, 2)[ok], nxt.reshape(-1, 2)[ok]
            if len(p0) > 4:
                M, _ = cv2.estimateAffinePartial2D(p0, p1, method=cv2.RANSAC)
                if M is not None:
                    H = M.astype(float)
                    H[:, 2] *= self.downscale
        self.prev, self.prev_pts = grey, pts
        return H


# --------------------------------------------------------------------------- tracks
class Track:
    TENTATIVE, TRACKED, LOST, REMOVED = "tentative", "tracked", "lost", "removed"

    def __init__(self, xyxy: np.ndarray, score: float, cls: int, kf: KalmanXYWH, frame: int):
        self.kf = kf
        self.mean, self.cov = kf.initiate(xyxy_to_xywh(xyxy))
        self.score = float(score)
        self.cls = int(cls)
        self.track_id = 0
        self.state = Track.TENTATIVE
        self.activated = False
        self.start_frame = frame
        self.frame = frame          # last frame it was matched
        self.det_index = -1         # index into this frame's detections, -1 if not matched

    @property
    def xyxy(self) -> np.ndarray:
        return xywh_to_xyxy(self.mean[:4])

    def predict(self) -> None:
        m = self.mean.copy()
        if self.state != Track.TRACKED:
            m[6] = m[7] = 0.0   # a lost box keeps its size (ByteTrack convention)
        self.mean, self.cov = self.kf.predict(m, self.cov)

    def warp(self, H: np.ndarray) -> None:
        """Apply a 2x3 camera-motion affine to the state (BoT-SORT eq. for CMC)."""
        R = H[:, :2]
        M = np.kron(np.eye(4), R)          # block-diag(R, R, R, R) on the 8-dim state
        self.mean = M @ self.mean
        self.mean[:2] += H[:, 2]
        self.cov = M @ self.cov @ M.T

    def update(self, xyxy: np.ndarray, score: float, cls: int, frame: int, det_index: int) -> None:
        self.mean, self.cov = self.kf.update(self.mean, self.cov, xyxy_to_xywh(xyxy))
        self.score, self.cls, self.frame, self.det_index = float(score), int(cls), frame, det_index
        self.state = Track.TRACKED
        self.activated = True


@dataclass
class TrackOutput:
    track_id: int
    xyxy: Tuple[float, float, float, float]   # Kalman-filtered box, pixels
    score: float
    cls: int
    det_index: int                             # which input detection it took this frame


# --------------------------------------------------------------------------- tracker
class BotSortTracker:
    """Frame-by-frame tracker. `update(xyxy, scores, classes, frame)` -> active tracks.

    Association is class-agnostic (a track takes the class of its latest detection), as in
    the BoT-SORT and ByteTrack papers' evaluation code paths for single-class MOT; a
    class-specific gate is left to the consumer.
    """

    def __init__(self, config: Optional[TrackerConfig] = None):
        self.cfg = config or TrackerConfig()
        self.kf = KalmanXYWH(self.cfg.std_weight_position, self.cfg.std_weight_velocity)
        self.cmc = SparseFlowCMC(self.cfg.cmc_downscale) if self.cfg.cmc == "sparse_flow" else None
        self.max_lost = max(1, int(round(self.cfg.frame_rate / 30.0 * self.cfg.track_buffer)))
        self.reset()

    def reset(self) -> None:
        self.frame_id = 0
        self._next_id = 1
        self.tracked: List[Track] = []    # tentative + confirmed tracks seen last frame
        self.lost: List[Track] = []
        self.last_cmc_ms = 0.0
        if self.cmc is not None:
            self.cmc.reset()

    # -- helpers -----------------------------------------------------------
    def _cost(self, tracks: List[Track], boxes: np.ndarray, scores: np.ndarray, fuse: bool) -> np.ndarray:
        if not tracks or not len(boxes):
            return np.zeros((len(tracks), len(boxes)))
        iou = iou_matrix(np.array([t.xyxy for t in tracks]), boxes)
        if fuse:
            iou = iou * scores[None, :]
        return 1.0 - iou

    def _new_id(self) -> int:
        i = self._next_id
        self._next_id += 1
        return i

    # -- main --------------------------------------------------------------
    def update(self, xyxy, scores, classes, frame: Optional[np.ndarray] = None,
               camera_motion: Optional[np.ndarray] = None) -> List[TrackOutput]:
        """One frame. `frame` (RGB) feeds camera-motion compensation; `camera_motion`, a
        2x3 affine from the previous frame to this one, replaces the estimate when the
        caller already has it (another estimator, or a cache in an evaluation)."""
        cfg = self.cfg
        self.frame_id += 1
        fid = self.frame_id
        xyxy = np.asarray(xyxy, dtype=float).reshape(-1, 4)
        scores = np.asarray(scores, dtype=float).reshape(-1)
        classes = np.asarray(classes).reshape(-1).astype(int)
        idx = np.arange(len(scores))

        hi = scores >= cfg.track_high_thresh
        lo = (scores >= cfg.track_low_thresh) & ~hi
        hi_idx, lo_idx = idx[hi], idx[lo]

        for t in self.tracked + self.lost:
            t.det_index = -1

        confirmed = [t for t in self.tracked if t.activated]
        unconfirmed = [t for t in self.tracked if not t.activated]
        pool = confirmed + self.lost
        for t in pool:
            t.predict()

        # camera-motion compensation of every predicted state
        H = None
        if camera_motion is not None:
            H = np.asarray(camera_motion, dtype=float).reshape(2, 3)
        elif self.cmc is not None and frame is not None:
            t0 = time.perf_counter()
            H = self.cmc.apply(frame)
            self.last_cmc_ms = (time.perf_counter() - t0) * 1e3
        if H is not None:
            if not np.allclose(H, np.eye(2, 3)):
                for t in pool + unconfirmed:
                    t.warp(H)

        # stage 1: high boxes vs confirmed + lost tracks
        cost = self._cost(pool, xyxy[hi_idx], scores[hi_idx], cfg.fuse_score)
        m1, um_tracks, um_hi = assign(cost, cfg.match_thresh)
        refound, kept = [], []
        for r, c in m1:
            t, d = pool[r], int(hi_idx[c])
            was_lost = t.state == Track.LOST
            t.update(xyxy[d], scores[d], classes[d], fid, d)
            (refound if was_lost else kept).append(t)

        # stage 2: low boxes vs tracks that were tracked last frame and are still unmatched
        remaining = [pool[r] for r in um_tracks if pool[r].state == Track.TRACKED]
        cost = self._cost(remaining, xyxy[lo_idx], scores[lo_idx], False)
        m2, um_rem, _ = assign(cost, cfg.second_match_thresh)
        for r, c in m2:
            d = int(lo_idx[c])
            remaining[r].update(xyxy[d], scores[d], classes[d], fid, d)
            kept.append(remaining[r])
        newly_lost = []
        for r in um_rem:
            remaining[r].state = Track.LOST
            newly_lost.append(remaining[r])

        # unconfirmed (one-frame) tracks vs leftover high boxes
        left_hi = hi_idx[um_hi]
        cost = self._cost(unconfirmed, xyxy[left_hi], scores[left_hi], cfg.fuse_score)
        m3, um_unc, um_left = assign(cost, cfg.unconfirmed_match_thresh)
        for r, c in m3:
            d = int(left_hi[c])
            unconfirmed[r].update(xyxy[d], scores[d], classes[d], fid, d)
            unconfirmed[r].track_id = unconfirmed[r].track_id or self._new_id()
            kept.append(unconfirmed[r])
        for r in um_unc:
            unconfirmed[r].state = Track.REMOVED

        # births: leftover high boxes confident enough
        born = []
        for c in um_left:
            d = int(left_hi[c])
            if scores[d] < cfg.new_track_thresh:
                continue
            t = Track(xyxy[d], scores[d], classes[d], self.kf, fid)
            t.det_index = d
            t.state = Track.TRACKED
            if fid == 1:          # first frame: no history to confirm against
                t.activated = True
                t.track_id = self._new_id()
            born.append(t)

        # bookkeeping: lost tracks age out
        still_lost = [t for t in self.lost if t.state == Track.LOST] + newly_lost
        still_lost = [t for t in still_lost if fid - t.frame <= self.max_lost]
        tracked = kept + refound + born
        # a lost track that duplicates a tracked one: keep the older of the two
        tracked, still_lost = self._dedupe(tracked, still_lost)
        self.tracked = tracked
        self.lost = still_lost

        out = []
        for t in self.tracked:
            if t.activated and t.frame == fid:
                x1, y1, x2, y2 = (float(v) for v in t.xyxy)
                out.append(TrackOutput(t.track_id, (x1, y1, x2, y2), t.score, t.cls, t.det_index))
        return out

    def _dedupe(self, tracked: List[Track], lost: List[Track]):
        if not tracked or not lost:
            return tracked, lost
        iou = iou_matrix(np.array([t.xyxy for t in tracked]), np.array([t.xyxy for t in lost]))
        drop_t, drop_l = set(), set()
        for i, j in zip(*np.nonzero(iou > self.cfg.duplicate_iou)):
            age_t = tracked[i].frame - tracked[i].start_frame
            age_l = lost[j].frame - lost[j].start_frame
            if age_t > age_l:
                drop_l.add(j)
            else:
                drop_t.add(i)
        return ([t for i, t in enumerate(tracked) if i not in drop_t],
                [t for j, t in enumerate(lost) if j not in drop_l])
