"""looming: time to contact from a single camera, on synthetic frames of a
textured wall (pinhole: image scale = Z0 / Z)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import looming  # noqa: E402

W, H = 320, 240
rng = np.random.default_rng(3)
TEX = cv2.GaussianBlur((rng.random((900, 900)) * 255).astype(np.uint8), (0, 0), 2.0)


def frame(scale, shift_x=0.0, cx=0.5, cy=0.5, wall=True):
    """The wall as seen at `scale` x its size at the start, panned by shift_x px.
    wall=False: only the left third is wall, the rest far away (no expansion)."""
    M = np.array([[scale, 0, W / 2 - scale * 450 + shift_x], [0, scale, H / 2 - scale * 450]], float)
    img = cv2.warpAffine(TEX, M, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    if not wall:
        far = cv2.warpAffine(TEX, np.array([[1, 0, -200 + shift_x], [0, 1, -300]], float), (W, H),
                             borderMode=cv2.BORDER_REFLECT)
        img[:, W // 3:] = far[:, W // 3:]
    return img


def fly(z0, v, dt, n, **kw):
    det = looming.LoomingDetector(hfov_deg=70, vfov_deg=50, warn_s=3.0)
    out = []
    for k in range(n):
        z = z0 - v * dt * k
        r = det.update(frame(z0 / z, **kw), k * dt)
        if r is not None:
            out.append((z / v, r))
    return out


def test_time_to_contact_of_an_approaching_wall():
    for true_tau, r in fly(z0=30.0, v=5.0, dt=0.1, n=40):
        if r.cells and true_tau > 1.0:
            assert r.min_tau_s == pytest.approx(true_tau, rel=0.25)
    tau, last = fly(z0=30.0, v=5.0, dt=0.1, n=50)[-1]
    assert last.danger and last.min_tau_s < 3.0


def test_far_wall_is_not_a_danger_yet():
    _, r = fly(z0=100.0, v=5.0, dt=0.1, n=3)[-1]
    assert r.cells and not r.danger and r.min_tau_s > 10


def test_panning_past_texture_is_not_looming():
    det = looming.LoomingDetector()
    for k in range(10):
        r = det.update(frame(1.0, shift_x=8.0 * k), 0.1 * k)
    assert r.cells and all(c.tau_s > 30 for c in r.cells)


def test_only_the_cells_on_the_wall_loom():
    res = fly(z0=20.0, v=5.0, dt=0.1, n=25, wall=False)
    _, r = res[-1]
    left = [c for c in r.cells if c.col == 0]
    right = [c for c in r.cells if c.col == 2]
    assert left and min(c.tau_s for c in left) < 3.0
    assert all(c.tau_s > 30 for c in right)
    assert r.az_deg > 0                     # nearest is to the left (CCW +)


def test_looming_sensor_gives_ranges_ahead():
    k = {"i": 0}
    z0, v, dt = 25.0, 5.0, 0.1

    def frames():
        i = k["i"]
        k["i"] += 1
        return frame(z0 / (z0 - v * dt * i)), i * dt

    s = looming.LoomingSensor(frames)
    az = list(range(0, 360, 10))
    el = [-10.0, 0.0, 10.0]
    out = None
    for i in range(30):
        pose = (0.0, v * dt * i, 10.0, 0.0)              # flying north, facing north
        out = s.scan(pose, az, el, 40.0)
    ahead = out[1, az.index(90)]
    z_now = z0 - v * dt * 29
    assert np.isfinite(ahead) and ahead == pytest.approx(z_now, rel=0.35)
    assert np.isnan(out[1, az.index(270)])               # nothing known behind
