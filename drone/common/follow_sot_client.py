"""Daemon side of the EdgeTAM follow-me sidecar (follow_sot_server.py).

Python 3.8, numpy only: runs inside the aircraft daemon. The sidecar itself needs
Python >= 3.10 and torch (JetPack 6); see follow_sot_server.py for the protocol.

- `SotClient`: init(frame, box) -> track id, update(frame) -> SotResult. Frames go through
  a shared-memory segment this client owns (two slots, alternated, so a late reply to an
  old request can never describe a frame that has since been overwritten).
- `SotObservationSource`: a follow.FollowExecutor observation source. Until the lock is
  on something it passes the detector's sightings through; once the follow tracker has
  locked, it initialises the sidecar on that detection's box and from then on each tick's
  sighting is the sidecar's box, grounded like a detector box. If the sidecar reports the
  target lost for `reinit_after` ticks in a row (or stops answering), it falls back to the
  detector so the follow tracker's own re-acquisition rules take over.

Config (config.yaml, all off by default):
    follow:
      sot_sidecar: {enabled: false, port: 5799, timeout_s: 1.0, init_timeout_s: 10.0,
                    min_score: 0.5, reinit_after: 5}
"""
from __future__ import annotations

import itertools
import json
import socket
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

DEFAULT_PORT = 5799


@dataclass
class SotResult:
    box: Optional[tuple]      # (x1, y1, x2, y2) pixels, None when nothing was segmented
    score: float              # sidecar's visibility score, 0..1
    lost: bool
    ms: float = 0.0           # sidecar-side processing time


class SotClient:
    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT,
                 timeout_s: float = 1.0, init_timeout_s: float = 10.0):
        if host not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("the follow-me sidecar is localhost only")
        self.addr = (host, int(port))
        self.timeout_s = float(timeout_s)
        self.init_timeout_s = float(init_timeout_s)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self._seq = itertools.count(1)
        self._shm = None
        self._slot_bytes = 0
        self._slot = 0
        self.track_id: Optional[int] = None

    # -- transport ---------------------------------------------------------
    def _request(self, msg: dict, timeout_s: float) -> Optional[dict]:
        seq = next(self._seq)
        msg = dict(msg, seq=seq)
        self.sock.sendto(json.dumps(msg).encode(), self.addr)
        deadline = time.monotonic() + timeout_s
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            self.sock.settimeout(left)
            try:
                data, _ = self.sock.recvfrom(65507)
            except socket.timeout:
                return None
            except OSError:
                return None
            try:
                rep = json.loads(data.decode())
            except ValueError:
                continue
            if rep.get("seq") == seq:
                return rep
            # a reply to an earlier request that timed out: drop it

    def _put_frame(self, rgb: np.ndarray) -> dict:
        from multiprocessing import shared_memory
        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        if rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError("frame must be H x W x 3 uint8 RGB")
        n = rgb.nbytes
        if self._shm is None or n > self._slot_bytes:
            self._close_shm()
            self._slot_bytes = n
            self._shm = shared_memory.SharedMemory(create=True, size=2 * n)
        self._slot ^= 1
        off = self._slot * self._slot_bytes
        self._shm.buf[off:off + n] = rgb.reshape(-1).view(np.uint8).data
        return {"shm": self._shm.name, "offset": off, "h": int(rgb.shape[0]), "w": int(rgb.shape[1])}

    def _close_shm(self) -> None:
        if self._shm is not None:
            try:
                self._shm.close()
                self._shm.unlink()
            except Exception:
                pass
            self._shm = None

    # -- API ---------------------------------------------------------------
    def ping(self, timeout_s: float = 1.0) -> Optional[dict]:
        return self._request({"op": "ping"}, timeout_s)

    def init(self, rgb: np.ndarray, box) -> Optional[int]:
        """Start tracking the object in `box` (x1, y1, x2, y2). Returns its track id."""
        rep = self._request({"op": "init", "frame": self._put_frame(rgb),
                             "box": [float(v) for v in box]}, self.init_timeout_s)
        if not rep or not rep.get("ok"):
            self.track_id = None
            return None
        self.track_id = int(rep["track_id"])
        self.last_init = _result(rep)
        return self.track_id

    def update(self, rgb: np.ndarray) -> Optional[SotResult]:
        """The tracked object's box in `rgb`, or None if the sidecar did not answer."""
        if self.track_id is None:
            return None
        rep = self._request({"op": "update", "track_id": self.track_id,
                             "frame": self._put_frame(rgb)}, self.timeout_s)
        if not rep:
            return None
        if not rep.get("ok"):
            return SotResult(None, 0.0, True)
        return _result(rep)

    def release(self) -> None:
        if self.track_id is not None:
            self._request({"op": "release", "track_id": self.track_id}, 0.2)
        self.track_id = None

    def close(self) -> None:
        try:
            self.release()
        finally:
            self._close_shm()
            self.sock.close()


def _result(rep: dict) -> SotResult:
    box = rep.get("box")
    return SotResult(tuple(float(v) for v in box) if box else None, float(rep.get("score", 0.0)),
                     bool(rep.get("lost", box is None)), float(rep.get("ms", 0.0)))


# --------------------------------------------------------------------------- follow source
def load_sot_config(path: Optional[Path] = None) -> dict:
    """config.yaml's follow.sot_sidecar section (next to this file on an aircraft), or {}."""
    path = Path(path) if path is not None else Path(__file__).resolve().parent / "config.yaml"
    if not path.exists():
        return {}
    try:
        import yaml
        with open(path) as f:
            cfg = yaml.safe_load(f) or {}
    except Exception:
        return {}
    sec = (cfg.get("follow") or {}).get("sot_sidecar") or {}
    return sec if isinstance(sec, dict) else {}


class SotObservationSource:
    """FollowExecutor observation source backed by the sidecar (see module docstring).

    Needs a backend with capture_frame(), detect(frame=...) and ground_bbox(...)
    (backends.HardwareBackend has all three).
    """

    def __init__(self, backend, client, query: str, min_score: float = 0.5,
                 reinit_after: int = 5):
        self.backend = backend
        self.client = client
        self.query = query
        self.min_score = float(min_score)
        self.reinit_after = int(reinit_after)
        self.active = False
        self.misses = 0
        self.inits = 0
        self.fallbacks = 0
        self._frame = None
        self._returned: list = []

    @classmethod
    def from_config(cls, backend, query: str, cfg: dict) -> Optional["SotObservationSource"]:
        if not cfg.get("enabled"):
            return None
        if not all(hasattr(backend, a) for a in ("capture_frame", "ground_bbox")):
            return None
        client = SotClient(port=int(cfg.get("port", DEFAULT_PORT)),
                           timeout_s=float(cfg.get("timeout_s", 1.0)),
                           init_timeout_s=float(cfg.get("init_timeout_s", 10.0)))
        if client.ping(timeout_s=1.0) is None:
            client.close()
            print("follow: SOT sidecar enabled but not answering; using the detector")
            return None
        return cls(backend, client, query, float(cfg.get("min_score", 0.5)),
                   int(cfg.get("reinit_after", 5)))

    def observe(self, executor) -> list:
        from follow import TargetObservation, observations_from_detections
        self._frame = self.backend.capture_frame()
        if self._frame is None:
            self._returned = []
            return []
        if self.active:
            r = self.client.update(self._frame)
            if r is None or r.lost or r.box is None or r.score < self.min_score:
                self.misses += 1
                if r is None or self.misses >= self.reinit_after:
                    self._deactivate()
                    # fall through to the detector this same tick
                else:
                    self._returned = []
                    return []
            else:
                self.misses = 0
                d = self.backend.ground_bbox(self.query, r.score, r.box, self._frame.shape)
                world = getattr(d, "world_xyz", None) if d is not None else None
                if world is None:
                    self._returned = []
                    return []
                tid = executor.tracker.source_track_id
                self._returned = [TargetObservation(label=self.query, confidence=r.score,
                                                    world_xy=(float(world[0]), float(world[1])),
                                                    track_id=tid, bbox=r.box)]
                return self._returned
        try:
            dets = self.backend.detect(frame=self._frame)
        except TypeError:
            dets = self.backend.detect()
        self._returned = observations_from_detections(dets)
        return self._returned

    def after_update(self, executor) -> None:
        """Start the sidecar on the detection the follow tracker just locked onto."""
        if self.active or self._frame is None:
            return
        obs = executor.tracker.last_observation
        if executor.tracker.state != "tracking" or obs is None or obs.bbox is None:
            return
        if not any(o is obs for o in self._returned):
            return      # locked on an earlier tick's sighting; wait for a fresh one
        if self.client.init(self._frame, obs.bbox) is not None:
            self.active = True
            self.misses = 0
            self.inits += 1

    def _deactivate(self) -> None:
        self.active = False
        self.misses = 0
        self.fallbacks += 1
        try:
            self.client.release()
        except Exception:
            pass

    def close(self) -> None:
        self.active = False
        self.client.close()
