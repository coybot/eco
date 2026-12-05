"""EdgeTAM follow-me sidecar: single-object tracking over localhost.

Runs in its OWN Python environment, not in the daemon's:
- EdgeTAM (github.com/facebookresearch/EdgeTAM, Apache-2.0) needs Python >= 3.10 and a
  recent torch. The aircraft today is JetPack 5 / Python 3.8, so running this there needs
  JetPack 6 first (a deploy step that needs the user's OK). Tested on a workstation GPU
  with torch 2.14 / Python 3.12 (drone/sim/results/detect_track/RESULTS.md).
- The daemon talks to it with follow_sot_client.SotClient (Python 3.8, no torch).

Protocol (one tracked object at a time, which is what follow-me needs):
- Control: JSON datagrams over UDP on 127.0.0.1 (default port 5799). Every request has a
  client sequence number `seq`; the reply echoes it, so a late reply to an old request
  is recognised and dropped.
    {"op": "ping"}                                 -> {"ok": true, "backend": ...}
    {"op": "init", "frame": F, "box": [x1,y1,x2,y2]} -> {"ok": true, "track_id": n,
                                                        "box": [...], "score": s, "lost": b}
    {"op": "update", "track_id": n, "frame": F}    -> {"ok": true, "box": [...] | null,
                                                        "score": s, "lost": b}
    {"op": "release", "track_id": n}               -> {"ok": true}
  F = {"shm": name, "offset": bytes, "h": H, "w": W}: where the RGB uint8 frame sits.
- Frames: POSIX shared memory (multiprocessing.shared_memory, Python 3.8+), written by the
  client, read here. A 1080p RGB frame is 6.2 MB, far over a UDP datagram; JPEG over a
  socket would cost an encode on the aircraft's CPU per frame and lose detail the tracker
  sees. A shared-memory copy is one memcpy, lossless, with no codec (measured in
  RESULTS.md). Both processes are on the same host by design, so nothing is lost.

`box` is x1, y1, x2, y2 in frame pixels; the returned box is the bounding box of EdgeTAM's
mask after stray fragments are dropped (see `mask_box`), `score` is sigmoid(object score logit) and `lost` is true when the mask is empty or
the object score says the object is not visible.

Run:  python3.10 follow_sot_server.py --edgetam-dir ~/EdgeTAM [--port 5799] [--device cuda]
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np

DEFAULT_PORT = 5799
MAX_DATAGRAM = 65507


# --------------------------------------------------------------------------- masks
def mask_box(mask: np.ndarray, keep_frac: float = 0.2) -> Optional[list]:
    """Bounding box (x1, y1, x2, y2) of a mask, ignoring stray fragments.

    EdgeTAM's mask sometimes carries a few pixels far from the object (seen in the
    follow simulation on a nearby person and at the image edge). The plain bounding box
    then stretches across the frame and the grounded position jumps by metres. Kept: the
    largest connected component, plus any component of at least `keep_frac` of its area
    that lies within one object-size of it, so a body split by an occluder stays whole.
    Without OpenCV the plain bounding box is returned.
    """
    ys, xs = np.nonzero(mask)
    if not len(xs):
        return None
    plain = [float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)]
    try:
        import cv2
    except ImportError:
        return plain
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if n <= 2:
        return plain
    comps = stats[1:]
    big = comps[int(np.argmax(comps[:, cv2.CC_STAT_AREA]))]
    bx, by, bw, bh = (int(v) for v in big[:4])
    reach = max(bw, bh)
    x1, y1, x2, y2 = bx, by, bx + bw, by + bh
    for c in comps:
        cx, cy, cw, ch, area = (int(v) for v in c[:5])
        if area < keep_frac * big[cv2.CC_STAT_AREA]:
            continue
        if cx > bx + bw + reach or cx + cw < bx - reach or cy > by + bh + reach or cy + ch < by - reach:
            continue
        x1, y1, x2, y2 = min(x1, cx), min(y1, cy), max(x2, cx + cw), max(y2, cy + ch)
    return [float(x1), float(y1), float(x2), float(y2)]


# --------------------------------------------------------------------------- frames
class FrameReader:
    """Attaches to the client's shared-memory segments by name and reads frames."""

    def __init__(self):
        self._segments = {}

    def read(self, spec: dict) -> np.ndarray:
        from multiprocessing import shared_memory
        name = spec["shm"]
        shm = self._segments.get(name)
        if shm is None:
            shm = shared_memory.SharedMemory(name=name)
            # Only the creator (the client) should unlink it. Before Python 3.13 an
            # attaching process registers the segment with its own resource tracker,
            # which would unlink it when this process exits.
            try:
                from multiprocessing import resource_tracker
                resource_tracker.unregister(shm._name, "shared_memory")
            except Exception:
                pass
            self._segments = {name: shm}   # the client uses one segment at a time
        h, w, off = int(spec["h"]), int(spec["w"]), int(spec.get("offset", 0))
        if off < 0 or off + h * w * 3 > shm.size:
            raise ValueError("frame does not fit the shared-memory segment")
        return np.ndarray((h, w, 3), dtype=np.uint8, buffer=shm.buf, offset=off).copy()

    def close(self) -> None:
        for shm in self._segments.values():
            try:
                shm.close()
            except Exception:
                pass
        self._segments = {}


# --------------------------------------------------------------------------- EdgeTAM
class EdgeTamBackend:
    """Frame-by-frame EdgeTAM on top of its SAM2-style video predictor.

    The predictor is written for a whole video loaded up front. Here frames arrive one at
    a time: each is preprocessed exactly as the predictor's own JPEG loader does (PIL
    resize to 1024x1024, ImageNet mean/std, float32 on the CPU), stored under the next
    frame index, and propagated for that one index. Outputs older than the memory window
    are dropped, so memory stays flat over a long follow. Inference runs under bf16
    autocast, as in the offline evaluation.
    """

    KEEP_FRAMES = 32      # > num_maskmem (7) and > max_obj_ptrs_in_encoder (16)

    def __init__(self, edgetam_dir: str, device: str = "cuda",
                 config: str = "configs/edgetam.yaml", checkpoint: Optional[str] = None):
        import torch
        sys.path.insert(0, str(Path(edgetam_dir).expanduser()))
        from sam2.build_sam import build_sam2_video_predictor
        ckpt = checkpoint or str(Path(edgetam_dir).expanduser() / "checkpoints" / "edgetam.pt")
        self.torch = torch
        self.device = device
        self.pred = build_sam2_video_predictor(config, ckpt, device=device)
        self.size = int(self.pred.image_size)
        self.mean = torch.tensor([0.485, 0.456, 0.406], dtype=torch.float32)[:, None, None]
        self.std = torch.tensor([0.229, 0.224, 0.225], dtype=torch.float32)[:, None, None]
        self.state = None
        self.frame_idx = -1
        self.name = "edgetam"

    def _tensor(self, rgb: np.ndarray):
        from PIL import Image
        img = np.array(Image.fromarray(rgb).resize((self.size, self.size))) / 255.0
        t = self.torch.from_numpy(img).permute(2, 0, 1).float()
        return (t - self.mean) / self.std

    def _new_state(self, rgb: np.ndarray) -> dict:
        from collections import OrderedDict
        h, w = rgb.shape[:2]
        s = {
            "images": {},
            "num_frames": 1 << 30,   # open-ended stream; only ever compared with >= 16
            "offload_video_to_cpu": True,
            "offload_state_to_cpu": False,
            "video_height": h,
            "video_width": w,
            "device": self.pred.device,
            "storage_device": self.pred.device,
            "point_inputs_per_obj": {},
            "mask_inputs_per_obj": {},
            "cached_features": {},
            "constants": {},
            "obj_id_to_idx": OrderedDict(),
            "obj_idx_to_id": OrderedDict(),
            "obj_ids": [],
            "output_dict": {"cond_frame_outputs": {}, "non_cond_frame_outputs": {}},
            "output_dict_per_obj": {},
            "temp_output_dict_per_obj": {},
            "consolidated_frame_inds": {"cond_frame_outputs": set(), "non_cond_frame_outputs": set()},
            "tracking_has_started": False,
            "frames_already_tracked": {},
        }
        return s

    def _step(self, idx: int):
        torch = self.torch
        out = None
        for fi, _, masks in self.pred.propagate_in_video(self.state, start_frame_idx=idx,
                                                         max_frame_num_to_track=0):
            out = masks
        od = self.state["output_dict"]
        cur = od["cond_frame_outputs"].get(idx) or od["non_cond_frame_outputs"].get(idx)
        logit = float(cur["object_score_logits"].float().reshape(-1)[0]) if cur is not None else -1.0
        box = mask_box((out[0, 0] > 0).cpu().numpy())
        score = 1.0 / (1.0 + float(np.exp(-logit)))
        return box, score, box is None or logit <= 0.0

    def _prune(self, idx: int) -> None:
        old = idx - self.KEEP_FRAMES
        if old < 1:
            return
        s = self.state
        for k in [k for k in s["images"] if 0 < k <= old]:
            del s["images"][k]
        for d in [s["output_dict"]["non_cond_frame_outputs"]] + \
                 [o["non_cond_frame_outputs"] for o in s["output_dict_per_obj"].values()]:
            for k in [k for k in d if k <= old]:
                del d[k]
        for k in [k for k in s["frames_already_tracked"] if 0 < k <= old]:
            del s["frames_already_tracked"][k]

    def init(self, rgb: np.ndarray, box) -> tuple:
        torch = self.torch
        with torch.inference_mode(), torch.autocast("cuda", dtype=torch.bfloat16, enabled=self.device.startswith("cuda")):
            self.state = self._new_state(rgb)
            self.state["images"][0] = self._tensor(rgb)
            self.pred._get_image_feature(self.state, frame_idx=0, batch_size=1)
            self.pred.add_new_points_or_box(self.state, frame_idx=0, obj_id=1,
                                            box=np.asarray(box, dtype=np.float32))
            self.frame_idx = 0
            return self._step(0)

    def update(self, rgb: np.ndarray) -> tuple:
        torch = self.torch
        if self.state is None:
            return None, 0.0, True
        with torch.inference_mode(), torch.autocast("cuda", dtype=torch.bfloat16, enabled=self.device.startswith("cuda")):
            self.frame_idx += 1
            self.state["images"][self.frame_idx] = self._tensor(rgb)
            r = self._step(self.frame_idx)
            self._prune(self.frame_idx)
            return r

    def release(self) -> None:
        self.state = None
        self.frame_idx = -1
        if self.device.startswith("cuda"):
            self.torch.cuda.empty_cache()


# --------------------------------------------------------------------------- server
class SotServer:
    """The UDP request loop. `backend` has init(rgb, box), update(rgb), release()."""

    def __init__(self, backend, host: str = "127.0.0.1", port: int = DEFAULT_PORT):
        if host not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("the follow-me sidecar binds to localhost only")
        self.backend = backend
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.port = self.sock.getsockname()[1]
        self.frames = FrameReader()
        self.track_id = 0
        self._running = False

    def handle(self, req: dict) -> dict:
        op = req.get("op")
        t0 = time.perf_counter()
        if op == "ping":
            return {"ok": True, "backend": getattr(self.backend, "name", "unknown")}
        if op == "init":
            rgb = self.frames.read(req["frame"])
            box, score, lost = self.backend.init(rgb, req["box"])
            self.track_id += 1
            return {"ok": True, "track_id": self.track_id, "box": box, "score": score,
                    "lost": bool(lost), "ms": (time.perf_counter() - t0) * 1e3}
        if op == "update":
            if int(req.get("track_id", -1)) != self.track_id:
                return {"ok": False, "error": "unknown track_id", "lost": True}
            rgb = self.frames.read(req["frame"])
            box, score, lost = self.backend.update(rgb)
            return {"ok": True, "box": box, "score": score, "lost": bool(lost),
                    "ms": (time.perf_counter() - t0) * 1e3}
        if op == "release":
            if int(req.get("track_id", -1)) == self.track_id:
                self.backend.release()
            return {"ok": True}
        return {"ok": False, "error": f"unknown op {op!r}"}

    def serve_forever(self, poll_s: float = 0.5) -> None:
        self._running = True
        self.sock.settimeout(poll_s)
        while self._running:
            try:
                data, addr = self.sock.recvfrom(MAX_DATAGRAM)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                req = json.loads(data.decode())
                if not isinstance(req, dict):
                    raise ValueError("request is not a JSON object")
            except Exception as e:
                req, rep = {}, {"ok": False, "error": f"bad request: {e}", "lost": True}
            else:
                try:
                    rep = self.handle(req)
                except Exception as e:   # one bad request must not take the sidecar down
                    rep = {"ok": False, "error": f"{type(e).__name__}: {e}", "lost": True}
            rep["seq"] = req.get("seq")
            try:
                self.sock.sendto(json.dumps(rep).encode(), addr)
            except OSError:
                pass

    def stop(self) -> None:
        self._running = False

    def close(self) -> None:
        self._running = False
        self.frames.close()
        try:
            self.sock.close()
        except OSError:
            pass


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--edgetam-dir", required=True, help="EdgeTAM checkout (with checkpoints/edgetam.pt)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--device", default="cuda")
    a = ap.parse_args(argv)
    server = SotServer(EdgeTamBackend(a.edgetam_dir, a.device), port=a.port)
    print(f"follow-me sidecar (EdgeTAM) on 127.0.0.1:{server.port}", flush=True)
    try:
        server.serve_forever()
    finally:
        server.close()


if __name__ == "__main__":
    main()
