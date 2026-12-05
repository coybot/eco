"""Our BoT-SORT-style multi-object tracker (mot_tracker.py), off-sim.

What these pin down, each a failure that would be silent in flight:
1. Identity: an object moving smoothly keeps one track id; two crossing objects keep theirs.
2. ByteTrack's second stage: a low-score box (partly occluded) keeps the track alive
   instead of letting it drop and come back under a new id.
3. Birth needs confirmation after frame 1: a one-frame false positive never becomes a track.
4. Lost tracks expire after the buffer and are not resurrected by an unrelated box.
5. Camera-motion compensation: when the whole image shifts (the aircraft moved), tracks
   follow the shift rather than losing every object at once.
6. det_index: each output says which input box it took, which is how PerceptionService
   attaches track_id to its detections.

Run: python3 -m pytest drone/common/tests/test_mot_tracker.py -v
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mot_tracker  # noqa: E402
from mot_tracker import (  # noqa: E402
    BotSortTracker, KalmanXYWH, TrackerConfig, assign, iou_matrix, xywh_to_xyxy, xyxy_to_xywh,
)


def _cfg(**kw):
    kw.setdefault("cmc", "none")
    return TrackerConfig(**kw)


def _box(cx, cy, w=20.0, h=40.0):
    return [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2]


def _ids(out):
    return {o.det_index: o.track_id for o in out}


# ------------------------------------------------------------------ building blocks
def test_box_conversions_round_trip():
    b = np.array([[10.0, 20.0, 50.0, 100.0]])
    assert np.allclose(xywh_to_xyxy(xyxy_to_xywh(b)), b)


def test_iou_matrix_basic():
    a = np.array([[0, 0, 10, 10]])
    b = np.array([[0, 0, 10, 10], [5, 0, 15, 10], [20, 20, 30, 30]])
    assert np.allclose(iou_matrix(a, b), [[1.0, 50 / 150, 0.0]])
    assert iou_matrix(np.zeros((0, 4)), b).shape == (0, 3)


def test_assign_respects_the_cost_limit():
    cost = np.array([[0.1, 0.9], [0.95, 0.2]])
    m, ur, uc = assign(cost, 0.8)
    assert sorted(m) == [(0, 0), (1, 1)] and ur == [] and uc == []
    m, ur, uc = assign(np.array([[0.9]]), 0.8)
    assert m == [] and ur == [0] and uc == [0]


def test_assign_greedy_fallback_matches_on_easy_cases(monkeypatch):
    monkeypatch.setattr(mot_tracker, "_lsa", None)
    m, ur, uc = assign(np.array([[0.1, 0.9], [0.95, 0.2], [0.3, 0.3]]), 0.8)
    assert sorted(m) == [(0, 0), (1, 1)] and ur == [2] and uc == []


def test_kalman_learns_a_constant_velocity():
    kf = KalmanXYWH(1 / 20, 1 / 160)
    mean, cov = kf.initiate(np.array([100.0, 100.0, 20.0, 40.0]))
    for k in range(1, 30):
        mean, cov = kf.predict(mean, cov)
        mean, cov = kf.update(mean, cov, np.array([100.0 + 5 * k, 100.0, 20.0, 40.0]))
    assert abs(mean[4] - 5.0) < 0.3 and abs(mean[5]) < 0.3
    pred, _ = kf.predict(mean, cov)
    assert abs(pred[0] - (100 + 5 * 30)) < 2.0


# ------------------------------------------------------------------ behaviour
def test_smooth_motion_keeps_one_id_and_first_frame_tracks_are_live():
    trk = BotSortTracker(_cfg())
    ids = set()
    for f in range(40):
        out = trk.update([_box(100 + 3 * f, 200)], [0.9], [0])
        assert len(out) == 1
        ids.add(out[0].track_id)
    assert ids == {1}


def test_two_crossing_objects_keep_their_ids():
    trk = BotSortTracker(_cfg())
    first = None
    for f in range(50):
        a = _box(50 + 6 * f, 200)       # left -> right
        b = _box(350 - 6 * f, 230)      # right -> left, offset so they overlap mid-way
        out = trk.update([a, b], [0.9, 0.85], [0, 0])
        got = _ids(out)
        if first is None:
            first = got
        assert got == first, f"frame {f}: {got} != {first}"


def test_low_score_box_keeps_the_track_alive():
    """Occlusion: the score drops below the high threshold for a few frames."""
    trk = BotSortTracker(_cfg(track_high_thresh=0.5, track_low_thresh=0.1, new_track_thresh=0.6))
    for f in range(10):
        out = trk.update([_box(100 + 2 * f, 200)], [0.9], [0])
    tid = out[0].track_id
    for f in range(10, 16):
        out = trk.update([_box(100 + 2 * f, 200)], [0.2], [0])
        assert [o.track_id for o in out] == [tid]
    out = trk.update([_box(100 + 2 * 16, 200)], [0.9], [0])
    assert [o.track_id for o in out] == [tid]


def test_low_score_box_alone_never_starts_a_track():
    trk = BotSortTracker(_cfg(track_high_thresh=0.5, new_track_thresh=0.6))
    for _ in range(5):
        assert trk.update([_box(100, 100)], [0.3], [0]) == []


def test_one_frame_false_positive_is_not_confirmed():
    trk = BotSortTracker(_cfg())
    trk.update([_box(100, 100)], [0.9], [0])           # frame 1: real object, confirmed
    out = trk.update([_box(100, 100), _box(400, 400)], [0.9, 0.9], [0, 0])
    assert len(out) == 1 and out[0].det_index == 0     # the blip is tentative
    out = trk.update([_box(100, 100)], [0.9], [0])     # blip gone -> never reported
    assert len(out) == 1
    out = trk.update([_box(100, 100), _box(300, 300)], [0.9, 0.9], [0, 0])
    out = trk.update([_box(100, 100), _box(300, 300)], [0.9, 0.9], [0, 0])
    assert len(out) == 2                               # seen twice in a row: confirmed


def test_brief_disappearance_is_recovered_with_the_same_id():
    trk = BotSortTracker(_cfg())
    for f in range(10):
        out = trk.update([_box(100 + 2 * f, 200)], [0.9], [0])
    tid = out[0].track_id
    for f in range(10, 15):
        assert trk.update([], [], []) == []
    out = trk.update([_box(100 + 2 * 15, 200)], [0.9], [0])
    assert [o.track_id for o in out] == [tid]


def test_lost_track_expires_after_the_buffer():
    trk = BotSortTracker(_cfg(track_buffer=5))
    for _ in range(5):
        out = trk.update([_box(100, 200)], [0.9], [0])
    tid = out[0].track_id
    for _ in range(8):
        trk.update([], [], [])
    assert trk.lost == []
    trk.update([_box(100, 200)], [0.9], [0])
    out = trk.update([_box(100, 200)], [0.9], [0])
    assert out and out[0].track_id != tid


def test_det_index_points_at_the_matched_input_box():
    trk = BotSortTracker(_cfg())
    trk.update([_box(100, 100), _box(300, 100)], [0.9, 0.9], [0, 1])
    out = trk.update([_box(302, 100), _box(101, 100)], [0.9, 0.9], [1, 0])  # order swapped
    by_det = _ids(out)
    assert by_det[0] == 2 and by_det[1] == 1
    assert {o.det_index: o.cls for o in out} == {0: 1, 1: 0}


def test_config_from_dict_ignores_unknown_keys():
    c = TrackerConfig.from_dict({"enabled": True, "track_high_thresh": 0.4, "bogus": 1})
    assert c.track_high_thresh == 0.4


# ------------------------------------------------------------------ camera motion
def _textured(h=240, w=320, seed=0):
    rng = np.random.default_rng(seed)
    img = (rng.random((h // 8, w // 8)) * 255).astype(np.uint8)
    img = np.kron(img, np.ones((8, 8), dtype=np.uint8))
    return np.dstack([img, img, img])


def test_sparse_flow_cmc_measures_a_pure_shift():
    pytest.importorskip("cv2")
    from mot_tracker import SparseFlowCMC
    big = _textured(400, 600)
    cmc = SparseFlowCMC(downscale=1)
    cmc.apply(big[100:340, 100:420])
    H = cmc.apply(big[100:340, 112:432])    # camera pans right 12 px -> scene moves left 12 px
    assert abs(H[0, 2] + 12) < 1.0 and abs(H[1, 2]) < 1.0
    assert np.allclose(H[:, :2], np.eye(2), atol=0.02)


def test_cmc_keeps_ids_through_a_fast_pan():
    """A 40 px/frame pan with boxes 20 px wide: without compensation the predicted boxes
    would not overlap the new ones and every id would be lost."""
    pytest.importorskip("cv2")
    big = _textured(600, 2400, seed=1)
    objs = [(300.0, 300.0), (500.0, 350.0), (700.0, 280.0)]   # static in the world
    trk = BotSortTracker(TrackerConfig(cmc="sparse_flow", cmc_downscale=1))
    first = None
    for f in range(12):
        x0 = 40 * f
        frame = big[100:500, x0:x0 + 1000]
        boxes = [_box(ox - x0, oy - 100) for ox, oy in objs]
        out = trk.update(boxes, [0.9, 0.9, 0.9], [0, 0, 0], frame)
        got = _ids(out)
        if first is None:
            first = got
        assert got == first, f"frame {f}: {got}"
