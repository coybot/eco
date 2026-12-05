"""The follow-me sidecar protocol and the follow observation source, without EdgeTAM.

The real sidecar needs torch + EdgeTAM (Python >= 3.10); here SotServer runs with a fake
backend in a thread so the daemon-side client is exercised over real UDP and real shared
memory on Python 3.8:
1. Frames arrive intact through shared memory, at any size, slot after slot.
2. A late reply to a timed-out request is never taken as the answer to a newer one.
3. The server refuses a non-localhost bind; a bad request gets an error, not a crash.
4. SotObservationSource: detector until locked, then the sidecar's box with the lock's
   identity, then back to the detector after `reinit_after` lost ticks.

Run: python3 -m pytest drone/common/tests/test_follow_sot.py -v
"""
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from follow_sot_client import SotClient, SotObservationSource, load_sot_config  # noqa: E402
from follow_sot_server import SotServer  # noqa: E402


class FakeBackend:
    """Box = init box shifted by the frame's mean pixel value (proves the pixels arrived)."""
    name = "fake"

    def __init__(self, delay_s=0.0):
        self.box = None
        self.delay_s = delay_s
        self.lost_next = 0
        self.seen_shapes = []

    def init(self, rgb, box):
        self.box = [float(v) for v in box]
        self.seen_shapes.append(rgb.shape)
        return self.box, 0.9, False

    def update(self, rgb):
        time.sleep(self.delay_s)
        self.seen_shapes.append(rgb.shape)
        if self.lost_next > 0:
            self.lost_next -= 1
            return None, 0.1, True
        m = float(rgb.mean())
        return [v + m for v in self.box], 0.8, False

    def release(self):
        self.box = None


@pytest.fixture
def server():
    be = FakeBackend()
    srv = SotServer(be, port=0)
    th = threading.Thread(target=srv.serve_forever, kwargs={"poll_s": 0.05}, daemon=True)
    th.start()
    yield srv, be
    srv.stop()
    th.join(timeout=2)
    srv.close()


def _frame(h, w, value):
    return np.full((h, w, 3), value, dtype=np.uint8)


def test_ping_init_update_release(server):
    srv, be = server
    c = SotClient(port=srv.port, timeout_s=2.0)
    try:
        assert c.ping()["backend"] == "fake"
        tid = c.init(_frame(48, 64, 0), (10, 20, 30, 40))
        assert tid == 1 and c.last_init.box == (10.0, 20.0, 30.0, 40.0)
        r = c.update(_frame(48, 64, 7))
        assert r.box == (17.0, 27.0, 37.0, 47.0) and not r.lost and r.score == pytest.approx(0.8)
        # bigger frame: the segment is re-created, pixels still arrive intact
        r = c.update(_frame(480, 640, 3))
        assert r.box == (13.0, 23.0, 33.0, 43.0)
        assert be.seen_shapes == [(48, 64, 3), (48, 64, 3), (480, 640, 3)]
        c.release()
        assert c.update(_frame(48, 64, 1)) is None
    finally:
        c.close()


def test_frame_content_round_trips_exactly(server):
    srv, be = server
    got = {}

    def init(rgb, box):
        got["rgb"] = rgb
        return list(box), 1.0, False
    be.init = init
    c = SotClient(port=srv.port, timeout_s=2.0)
    try:
        rgb = (np.arange(37 * 53 * 3) % 251).astype(np.uint8).reshape(37, 53, 3)
        assert c.init(rgb, (0, 0, 1, 1)) == 1
        assert np.array_equal(got["rgb"], rgb)
    finally:
        c.close()


def test_late_reply_is_not_mistaken_for_the_next_answer(server):
    srv, be = server
    c = SotClient(port=srv.port, timeout_s=0.15)
    try:
        c.init(_frame(8, 8, 0), (0, 0, 4, 4))
        be.delay_s = 0.4
        assert c.update(_frame(8, 8, 1)) is None          # timed out; reply arrives later
        be.delay_s = 0.0
        c.timeout_s = 2.0
        r = c.update(_frame(8, 8, 2))
        assert r.box == (2.0, 2.0, 6.0, 6.0), "took the stale reply for frame value 1"
    finally:
        c.close()


def test_unknown_track_and_bad_requests_get_errors(server):
    srv, _ = server
    c = SotClient(port=srv.port, timeout_s=2.0)
    try:
        c.init(_frame(8, 8, 0), (0, 0, 4, 4))
        c.track_id = 99
        r = c.update(_frame(8, 8, 0))
        assert r.lost and r.box is None
        assert c._request({"op": "nope"}, 1.0)["ok"] is False
        c.sock.sendto(b"not json", c.addr)
        assert c.ping()["ok"]                              # still serving
    finally:
        c.close()


def test_localhost_only():
    with pytest.raises(ValueError):
        SotServer(FakeBackend(), host="0.0.0.0", port=0)
    with pytest.raises(ValueError):
        SotClient(host="10.0.0.1")


def test_config_section(tmp_path):
    p = tmp_path / "config.yaml"
    p.write_text("follow:\n  sot_sidecar: {enabled: true, port: 6001}\n")
    assert load_sot_config(p) == {"enabled": True, "port": 6001}
    assert load_sot_config(tmp_path / "missing.yaml") == {}


# ------------------------------------------------------------------ observation source
class _Det:
    def __init__(self, label, score, bbox, world, track_id=None):
        self.label, self.score, self.bbox, self.world_xyz, self.track_id = label, score, bbox, world, track_id


class _FollowBackend:
    def __init__(self):
        self.frame_value = 0
        self.detections = [_Det("person", 0.9, (10, 10, 20, 40), (3.0, 0.0, 0.0), 4)]

    def capture_frame(self):
        self.frame_value += 1
        return _frame(60, 80, self.frame_value)

    def detect(self, frame=None):
        return list(self.detections)

    def ground_bbox(self, label, score, bbox, shape):
        # pretend range from box x: world x = 3 + box x1 / 100
        return _Det(label, score, bbox, (3.0 + bbox[0] / 100.0, 0.0, 0.0))

    def get_pose(self):
        return (0.0, 0.0, 5.0, 0.0)

    def drive(self, *a):
        pass


def test_source_uses_detector_until_locked_then_the_sidecar(server):
    from follow import FollowExecutor
    from vehicle_class import get_class
    srv, be = server
    backend = _FollowBackend()
    client = SotClient(port=srv.port, timeout_s=2.0)
    src = SotObservationSource(backend, client, "person", min_score=0.5, reinit_after=2)
    ex = FollowExecutor(backend, get_class("quadcopter"), "person", observation_source=src)
    t0 = 1000.0
    ex.step(now=t0)                         # detector sighting -> lock -> sidecar init
    assert src.active and src.inits == 1 and be.box == [10.0, 10.0, 20.0, 40.0]
    assert ex.tracker.source_track_id == 4
    backend.detections = []                 # the detector loses the person entirely
    ex.step(now=t0 + 0.25)                  # sidecar still has it
    assert ex.tracker.state == "tracking" and ex.tracker.source_track_id == 4
    assert ex.tracker.last_observation.bbox == (12.0, 12.0, 22.0, 42.0)   # frame value 2
    be.lost_next = 5
    ex.step(now=t0 + 0.5)                   # 1 miss: coast, stay on the sidecar
    assert src.active
    ex.step(now=t0 + 0.75)                  # 2 misses = reinit_after: back to the detector
    assert not src.active and src.fallbacks == 1
    ex.stop()
    assert client.sock.fileno() == -1       # closed with the executor


def test_mask_box_drops_stray_fragments_but_keeps_an_occluded_body():
    pytest.importorskip("cv2")
    from follow_sot_server import mask_box
    m = np.zeros((480, 640), bool)
    m[130:240, 305:334] = True                  # the person
    assert mask_box(m) == [305.0, 130.0, 334.0, 240.0]
    m[150:153, 560:567] = True                  # a few stray pixels on someone else
    assert mask_box(m) == [305.0, 130.0, 334.0, 240.0]
    m[180:195, 305:334] = False                 # an occluder splits the body in two
    assert mask_box(m) == [305.0, 130.0, 334.0, 240.0]
    assert mask_box(np.zeros((4, 4), bool)) is None
