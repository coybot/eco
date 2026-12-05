"""Detector output parsing and the perception config, without model files.

1. YOLO labels: the 9-class domain detector (yolov8n_domain_v3) used to be labelled with
   COCO names, so its 'vehicle' came out as 'bicycle' and 'drone' as 'motorcycle'.
2. RF-DETR: no NMS, rfdetr's top-k over (query x class), normalised cx,cy,w,h boxes,
   VisDrone classes mapped onto the daemon's nouns with the raw class kept.
3. PerceptionService: the default is unchanged; `detector: rfdetr` selects RF-DETR and
   falls back to YOLO when the file is missing; tracking attaches track_id.
4. setup_models: the domain detector is saved under its real (v3) name, and a local
   ONNX can be installed for RF-DETR.

Run: python3 -m pytest drone/common/tests/test_perception_detectors.py -v
"""
import sys
from pathlib import Path

import numpy as np
import pytest

COMMON = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(COMMON))
sys.path.insert(0, str(COMMON.parent / "models"))

import perception  # noqa: E402
from perception import (  # noqa: E402
    COCO_CLASSES, DOMAIN_CLASSES, VISDRONE_CLASSES, VISDRONE_TO_DAEMON, PerceptionService,
    RfDetrDetector, TensorRTDetector, yolo_class_names,
)


# ------------------------------------------------------------------ YOLO labels
def _yolo_without_model(meta_names=None):
    d = TensorRTDetector.__new__(TensorRTDetector)
    d.confidence_threshold = 0.5
    d._metadata_names = meta_names
    d.class_names = None
    return d


def _yolo_output(num_classes, cls, score=0.9):
    out = np.zeros((1, 4 + num_classes, 8400), dtype=np.float32)
    out[0, :4, 0] = [320, 320, 100, 100]
    out[0, 4 + cls, 0] = score
    return out


def test_domain_detector_gets_domain_labels_not_coco():
    d = _yolo_without_model()
    (label, conf, bbox), = d._postprocess(_yolo_output(9, 2), (640, 640, 3))
    assert label == "vehicle" == DOMAIN_CLASSES[2]
    (label, _, _), = d._postprocess(_yolo_output(9, 4), (640, 640, 3))
    assert label == "drone"


def test_coco_model_still_gets_coco_labels():
    d = _yolo_without_model()
    (label, _, _), = d._postprocess(_yolo_output(80, 2), (640, 640, 3))
    assert label == "car" == COCO_CLASSES[2]


def test_onnx_metadata_names_win():
    d = _yolo_without_model(["a", "b", "c"])
    (label, _, _), = d._postprocess(_yolo_output(3, 1), (640, 640, 3))
    assert label == "b"


def test_unknown_head_size_is_not_given_borrowed_names():
    assert yolo_class_names(5) == ["class_0", "class_1", "class_2", "class_3", "class_4"]


def test_ultralytics_metadata_parse():
    assert perception._parse_ultralytics_names({"names": "{0: 'person', 1: 'car'}"}) == ["person", "car"]
    assert perception._parse_ultralytics_names({"names": "not python"}) is None
    assert perception._parse_ultralytics_names({}) is None


# ------------------------------------------------------------------ RF-DETR
class _FakeInput:
    name = "input"
    shape = [1, 3, 64, 64]


class _FakeSession:
    """Stands in for onnxruntime.InferenceSession: fixed (boxes, logits) outputs."""

    def __init__(self, boxes, logits):
        self.boxes, self.logits = boxes, logits
        self.fed = None

    def get_inputs(self):
        return [_FakeInput()]

    def get_providers(self):
        return ["CPUExecutionProvider"]

    def run(self, _names, feed):
        self.fed = feed
        return [self.logits[None], self.boxes[None]]   # order deliberately logits-first


def _rfdetr(boxes, logits, threshold=0.5):
    d = RfDetrDetector.__new__(RfDetrDetector)
    d.confidence_threshold = threshold
    d.class_names = list(VISDRONE_CLASSES)
    d.label_map = dict(VISDRONE_TO_DAEMON)
    d.num_select = 300
    d.model_path = "fake.onnx"
    d.session = _FakeSession(boxes, logits)
    d._input_name = "input"
    d._input_hw = (64, 64)
    return d


def _logit(p):
    return float(np.log(p / (1 - p)))


def test_rfdetr_postprocess_boxes_scores_and_labels():
    q, c = 5, 11                                       # 10 classes + the extra logit
    logits = np.full((q, c), -10.0, dtype=np.float32)
    logits[0, 0] = _logit(0.9)                         # pedestrian
    logits[1, 4] = _logit(0.7)                         # van
    logits[2, 10] = _logit(0.99)                       # the extra logit: never a class
    logits[3, 3] = _logit(0.3)                         # car, below threshold
    boxes = np.array([[0.5, 0.5, 0.2, 0.4], [0.25, 0.25, 0.1, 0.1], [0.5, 0.5, 1, 1],
                      [0.1, 0.1, 0.1, 0.1], [0.9, 0.9, 0.5, 0.5]], dtype=np.float32)
    d = _rfdetr(boxes, logits)
    xyxy, sc, cls = d.postprocess(boxes, logits, (100, 200, 3))
    assert list(cls) == [0, 4]
    assert np.allclose(sc, [0.9, 0.7], atol=1e-5)
    assert np.allclose(xyxy[0], [80, 30, 120, 70])     # cx .5*200, cy .5*100, w 40, h 40
    assert np.allclose(xyxy[1], [40, 20, 60, 30])


def test_rfdetr_one_query_can_yield_two_classes_like_rfdetr_topk():
    logits = np.full((2, 11), -10.0, dtype=np.float32)
    logits[0, 3] = _logit(0.8)
    logits[0, 4] = _logit(0.6)
    boxes = np.array([[0.5, 0.5, 0.2, 0.2], [0.5, 0.5, 0.2, 0.2]], dtype=np.float32)
    _, sc, cls = _rfdetr(boxes, logits).postprocess(boxes, logits, (10, 10, 3))
    assert list(cls) == [3, 4] and sc[0] > sc[1]


def test_rfdetr_boxes_are_clamped_to_the_image():
    logits = np.full((1, 11), -10.0, dtype=np.float32)
    logits[0, 3] = 5.0
    boxes = np.array([[0.95, 0.05, 0.3, 0.3]], dtype=np.float32)
    xyxy, _, _ = _rfdetr(boxes, logits).postprocess(boxes, logits, (100, 100, 3))
    assert xyxy.min() >= 0 and xyxy[:, [0, 2]].max() <= 100 and xyxy[:, [1, 3]].max() <= 100


def test_rfdetr_detect_maps_labels_and_keeps_the_raw_class():
    pytest.importorskip("cv2")
    logits = np.full((3, 11), -10.0, dtype=np.float32)
    logits[0, 1] = 3.0    # people -> person
    logits[1, 4] = 2.0    # van -> car
    logits[2, 9] = 1.0    # motor -> motorcycle
    boxes = np.array([[0.5, 0.5, 0.2, 0.4]] * 3, dtype=np.float32)
    d = _rfdetr(boxes, logits)
    out = d.detect(np.zeros((48, 80, 3), dtype=np.uint8))
    assert [(o[0], o[3]) for o in out] == [("person", "people"), ("car", "van"), ("motorcycle", "motor")]
    x = d.session.fed["input"]
    assert x.shape == (1, 3, 64, 64) and x.dtype == np.float32
    # black pixels normalise to -mean/std
    assert np.allclose(x[0, :, 0, 0], -RfDetrDetector.MEAN / RfDetrDetector.STD, atol=1e-5)


def test_visdrone_map_covers_every_class_with_known_nouns():
    for c in VISDRONE_CLASSES:
        assert VISDRONE_TO_DAEMON[c] in perception.DistanceEstimator.KNOWN_HEIGHTS


# ------------------------------------------------------------------ PerceptionService
class _ListDetector:
    def __init__(self, frames):
        self.frames = list(frames)

    def detect(self, _frame):
        return self.frames.pop(0)


def test_default_config_keeps_todays_detector_order():
    ps = PerceptionService(config={})
    assert ps.detector_kind == "auto" and ps.prefer_open_vocab and ps.tracker is None
    assert ps.detector_threshold == ps.confidence_threshold == 0.5


def test_rfdetr_selected_by_config_and_falls_back_when_missing(tmp_path, monkeypatch):
    calls = []

    class _Yolo:
        def __init__(self, confidence_threshold):
            calls.append(confidence_threshold)

    monkeypatch.setattr(perception, "TensorRTDetector", _Yolo)
    ps = PerceptionService(config={"detector": "rfdetr",
                                   "rfdetr": {"model": str(tmp_path / "missing.onnx"),
                                              "confidence_threshold": 0.4}})
    assert not ps.prefer_open_vocab and ps.confidence_threshold == 0.4
    assert isinstance(ps._get_detector(), _Yolo) and calls == [0.4]


def test_rfdetr_selected_by_config_loads_it(monkeypatch):
    made = {}

    class _Rf:
        def __init__(self, model_path, confidence_threshold):
            made.update(model_path=model_path, thr=confidence_threshold)

    monkeypatch.setattr(perception, "RfDetrDetector", _Rf)
    ps = PerceptionService(config={"detector": "rfdetr", "rfdetr": {"model": "models/x.onnx"},
                                   "tracking": {"enabled": True, "track_low_thresh": 0.1,
                                                "cmc": "none"}})
    assert isinstance(ps._get_detector(), _Rf)
    assert made["model_path"] == str(perception.COMMON_DIR / "models/x.onnx")
    assert made["thr"] == pytest.approx(0.1)          # lowered to the tracker's floor


def test_tracking_attaches_stable_track_ids_and_filters_weak_untracked_boxes():
    frames = []
    for f in range(4):
        frames.append([("person", 0.9, (100 + 2 * f, 100, 120 + 2 * f, 160), "pedestrian"),
                       ("car", 0.2, (400, 300, 460, 340), "car")])   # weak, never tracked
    ps = PerceptionService(config={"tracking": {"enabled": True, "track_high_thresh": 0.5,
                                                "track_low_thresh": 0.1, "new_track_thresh": 0.6,
                                                "cmc": "none"}})
    ps.detector = _ListDetector(frames)
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    seen = []
    for _ in range(4):
        dets = ps.detect(img)
        assert [d.label for d in dets] == ["person"]
        seen.append(dets[0].track_id)
        assert dets[0].raw_label == "pedestrian"
        assert dets[0].to_dict()["track_id"] == dets[0].track_id
    assert seen == [1, 1, 1, 1]


def test_tracking_off_leaves_track_id_none():
    ps = PerceptionService(config={})
    ps.detector = _ListDetector([[("person", 0.9, (0, 0, 10, 40))]])
    d, = ps.detect(np.zeros((100, 100, 3), dtype=np.uint8))
    assert d.track_id is None and "track_id" not in d.to_dict()


def test_load_perception_config_reads_the_section(tmp_path):
    p = tmp_path / "config.yaml"
    p.write_text("perception:\n  detector: rfdetr\n  tracking: {enabled: false}\nother: 1\n")
    assert perception.load_perception_config(p) == {"detector": "rfdetr", "tracking": {"enabled": False}}
    assert perception.load_perception_config(tmp_path / "none.yaml") == {}


# ------------------------------------------------------------------ setup_models
def test_domain_detector_is_saved_under_its_real_name(tmp_path, monkeypatch):
    import setup_models

    got = {}

    class _Resp:
        def raise_for_status(self):
            pass

        def iter_content(self, chunk_size):
            yield b"onnx-bytes"

    import types
    fake_requests = types.SimpleNamespace(get=lambda url, **kw: got.setdefault("url", url) and _Resp())
    monkeypatch.setitem(sys.modules, "requests", fake_requests)
    setup_models.domain_detector(tmp_path)
    assert got["url"].endswith("/yolov8n_domain_v3.onnx")
    assert (tmp_path / "yolov8n_domain_v3.onnx").read_bytes() == b"onnx-bytes"
    assert not (tmp_path / "yolov8n_domain_v1.onnx").exists()


def test_local_onnx_install(tmp_path):
    import setup_models
    src = tmp_path / "exported.onnx"
    src.write_bytes(b"\x08\x07model")
    models = tmp_path / "models"
    models.mkdir()
    out = setup_models.install_local_onnx(src, models)
    assert out == models / "rfdetr_nano_visdrone.onnx" and out.read_bytes() == src.read_bytes()
    src.write_bytes(b"\x08\x07newer")
    setup_models.install_local_onnx(src, models)                    # no --force: kept
    assert out.read_bytes().endswith(b"model")
    setup_models.install_local_onnx(src, models, force=True)
    assert out.read_bytes().endswith(b"newer")
    with pytest.raises(FileNotFoundError):
        setup_models.install_local_onnx(tmp_path / "nope.onnx", models)
    bad = tmp_path / "weights.pth"
    bad.write_bytes(b"x")
    with pytest.raises(ValueError):
        setup_models.install_local_onnx(bad, models)
