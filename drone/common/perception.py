"""
Perception Service - On-device object detection with distance estimation.

Provides YOLOv8-based object detection running on Jetson Orin GPU via TensorRT,
with fallback to ONNX Runtime for development machines.

Works with either OAK-D or RealSense cameras via the camera abstraction.
"""
# Signatures below use builtin generics (list[Detection]). Python 3.8 evaluates
# annotations eagerly and raises "'type' object is not subscriptable" on import,
# which takes down the whole mission path via reasoning_loop. Keep this until
# every drone image is on 3.9+.
from __future__ import annotations

import sys
import time
import numpy as np
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

# Add parent for imports
COMMON_DIR = Path(__file__).parent.absolute()
DRONE_DIR = COMMON_DIR.parent
sys.path.insert(0, str(DRONE_DIR))

# COCO class names (80 classes) — used by the stock yolov8n.onnx baseline.
COCO_CLASSES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
    'toothbrush'
]

# Domain class names for the coybot-trained detector (v1+).
# Matches the category order in drone-data/dataset.yaml / sim_dataset_recorder.CLASS_NAMES.
# Switch to this by loading yolov8n_domain_v1.onnx (or .engine) instead of yolov8n.
DOMAIN_CLASSES = [
    'person', 'person_aerial', 'vehicle', 'bicycle_motorcycle',
    'drone', 'landing_pad', 'powerline_pole', 'animal', 'boat',
]

# VisDrone2019-DET category order (category id - 1). The RF-DETR Nano fine-tune in
# edge-models/t1-detect was trained on these 10 classes in this order.
VISDRONE_CLASSES = [
    'pedestrian', 'people', 'bicycle', 'car', 'van', 'truck', 'tricycle',
    'awning-tricycle', 'bus', 'motor',
]

# VisDrone class -> the label the daemon's consumers already use (COCO-style nouns that
# DistanceEstimator.KNOWN_HEIGHTS, labels_match() and the reasoning loop understand).
# The raw VisDrone class is kept on the detection as `raw_label`.
VISDRONE_TO_DAEMON = {
    'pedestrian': 'person',
    'people': 'person',
    'bicycle': 'bicycle',
    'car': 'car',
    'van': 'car',
    'truck': 'truck',
    'tricycle': 'vehicle',
    'awning-tricycle': 'vehicle',
    'bus': 'bus',
    'motor': 'motorcycle',
}


def yolo_class_names(num_classes: int, metadata_names: Optional[list] = None) -> list:
    """Class names for a YOLOv8 head with `num_classes` outputs.

    The ONNX file's own `names` metadata wins when it has the right length (ultralytics
    writes it on export). Otherwise the head size decides: 80 is the stock COCO model,
    9 is the coybot domain detector (yolov8n_domain_v1/v3). Anything else gets
    `class_<i>` rather than a wrong name borrowed from another model.
    """
    if metadata_names and len(metadata_names) == num_classes:
        return list(metadata_names)
    if num_classes == len(COCO_CLASSES):
        return list(COCO_CLASSES)
    if num_classes == len(DOMAIN_CLASSES):
        return list(DOMAIN_CLASSES)
    return ['class_%d' % i for i in range(num_classes)]


def _parse_ultralytics_names(meta: Optional[dict]) -> Optional[list]:
    """ultralytics stores names as a Python dict literal string: "{0: 'person', ...}"."""
    if not meta or 'names' not in meta:
        return None
    import ast
    try:
        names = ast.literal_eval(meta['names'])
    except (ValueError, SyntaxError):
        return None
    if isinstance(names, dict):
        return [str(names[k]) for k in sorted(names)]
    if isinstance(names, (list, tuple)):
        return [str(n) for n in names]
    return None


@dataclass
class Detection:
    """A single detected object with estimated distance and direction."""
    
    label: str              # COCO class name: person, door, car, chair, etc.
    confidence: float       # Detection confidence 0.0 - 1.0
    bbox: tuple             # Bounding box (x1, y1, x2, y2) in pixels
    distance_m: float       # Estimated distance in meters (from object size)
    direction_deg: float    # Direction relative to drone heading (-180 to 180)
    track_id: Optional[int] = None   # set when perception.tracking is on (mot_tracker)
    raw_label: Optional[str] = None  # the detector's own class when `label` was mapped

    def to_dict(self) -> dict:
        """Convert to dictionary for JSON serialization."""
        d = {
            'label': self.label,
            'confidence': round(self.confidence, 2),
            'bbox': self.bbox,
            'distance_m': round(self.distance_m, 1),
            'direction_deg': round(self.direction_deg, 0)
        }
        if self.track_id is not None:
            d['track_id'] = int(self.track_id)
        if self.raw_label is not None and self.raw_label != self.label:
            d['raw_label'] = self.raw_label
        return d


class DistanceEstimator:
    """
    Estimate distance to objects from their apparent size in the image.
    
    Uses the pinhole camera model: distance = (real_height * focal_length) / pixel_height
    """
    
    # Known real-world heights in meters for common COCO objects
    KNOWN_HEIGHTS = {
        'person': 1.7,
        'bicycle': 1.0,
        'car': 1.5,
        'motorcycle': 1.1,
        'bus': 3.0,
        'truck': 2.5,
        'chair': 0.9,
        'couch': 0.85,
        'bed': 0.6,
        'dining table': 0.75,
        'toilet': 0.4,
        'tv': 0.6,
        'laptop': 0.25,
        'refrigerator': 1.8,
        'door': 2.0,  # Note: 'door' is not in COCO, but useful
        'potted plant': 0.5,
        'clock': 0.3,
        'vase': 0.3,
        'bottle': 0.25,
        'cup': 0.1,
        'bowl': 0.08,
        'book': 0.25,
        'cell phone': 0.15,
        'backpack': 0.5,
        'umbrella': 1.0,
        'suitcase': 0.7,
        'dog': 0.5,
        'cat': 0.25,
        'bird': 0.15,
        # Added for OpenVocabDetector's default vocabulary (change D) — an
        # open-vocab target noun that isn't in COCO would otherwise silently
        # fall through to the generic 1.0m default below, which is a
        # meaningfully worse distance estimate for something car-sized or
        # building-sized than a real (if rough) per-class guess. Rough
        # estimates in the same spirit as the entries above, not measured.
        'vehicle': 1.5,
        'boat': 2.0,
        'building': 6.0,
        'tree': 6.0,
        'animal': 0.6,
        'tricycle': 1.6,
    }
    
    # Default focal length in pixels (approximate for 60-70° FOV at 720p)
    # This should be calibrated per camera for accuracy
    DEFAULT_FOCAL_LENGTH_PX = 600
    
    def __init__(self, focal_length_px: float = None):
        """
        Initialize distance estimator.
        
        Args:
            focal_length_px: Camera focal length in pixels. If None, uses default.
        """
        self.focal_length_px = focal_length_px or self.DEFAULT_FOCAL_LENGTH_PX
    
    def estimate(self, label: str, bbox: tuple, image_shape: tuple) -> float:
        """
        Estimate distance to detected object.
        
        Args:
            label: Object class label
            bbox: Bounding box (x1, y1, x2, y2) in pixels
            image_shape: Image shape (height, width, channels)
        
        Returns:
            Estimated distance in meters, or float('inf') if cannot estimate
        """
        known_height = self.KNOWN_HEIGHTS.get(label, 1.0)  # Default 1m for unknown
        
        x1, y1, x2, y2 = bbox
        bbox_height_px = y2 - y1
        
        if bbox_height_px < 10:  # Too small to estimate reliably
            return float('inf')
        
        # Pinhole camera model
        distance = (known_height * self.focal_length_px) / bbox_height_px
        
        return max(0.1, min(distance, 100.0))  # Clamp to reasonable range
    
    def estimate_direction(self, bbox: tuple, image_width: int, hfov_deg: float = 70.0) -> float:
        """
        Estimate direction to object relative to camera center.
        
        Args:
            bbox: Bounding box (x1, y1, x2, y2)
            image_width: Image width in pixels
            hfov_deg: Horizontal field of view in degrees
        
        Returns:
            Direction in degrees (-180 to 180), where 0 is straight ahead
        """
        x1, y1, x2, y2 = bbox
        bbox_center_x = (x1 + x2) / 2
        image_center_x = image_width / 2
        
        # Calculate angle from center
        offset_ratio = (bbox_center_x - image_center_x) / image_width
        direction_deg = offset_ratio * hfov_deg
        
        return direction_deg


class TensorRTDetector:
    """
    YOLOv8 object detector using TensorRT on Jetson Orin.
    
    Falls back to ONNX Runtime if TensorRT is not available (for development).
    """
    
    def __init__(self, model_path: str = None, confidence_threshold: float = 0.5):
        """
        Initialize detector.
        
        Args:
            model_path: Path to model file (.engine for TensorRT, .onnx for ONNX Runtime)
            confidence_threshold: Minimum confidence for detections
        """
        self.confidence_threshold = confidence_threshold
        self.model_path = model_path or self._find_model()
        self.engine = None
        self.session = None
        self.use_tensorrt = False
        self._metadata_names = None   # class names stored in the ONNX file, if any
        self.class_names = None       # resolved on the first output (head size known then)

        self._load_model()
    
    def _find_model(self) -> str:
        """Find model file. Preference order: domain TRT engine → domain ONNX → stock ONNX."""
        # Install layout: script in ~/drone-api, models in ~/drone-api/models
        # Repo layout: script in drone/common, models in drone/models
        models_dir = COMMON_DIR / 'models' if (COMMON_DIR / 'models').exists() else DRONE_DIR / 'models'

        # Domain-trained detector (coybot v1): try TRT then ONNX
        for name in ('yolov8n_domain_v3.engine', 'yolov8n_domain_v3.onnx',
                     'yolov8n_domain_v1.engine', 'yolov8n_domain_v1.onnx'):
            p = models_dir / name
            if p.exists():
                return str(p)

        # Stock COCO baseline
        for name in ('yolov8n.engine', 'yolov8n.onnx'):
            p = models_dir / name
            if p.exists():
                return str(p)

        raise FileNotFoundError(
            f"No YOLOv8 model found in {models_dir}. "
            "Run 'python setup_models.py --domain-detector' to download."
        )
    
    def _load_model(self):
        """Load model, trying TensorRT first, then ONNX Runtime."""
        if self.model_path.endswith('.engine'):
            self._load_tensorrt()
        else:
            self._load_onnx()
    
    def _load_tensorrt(self):
        """Load TensorRT engine."""
        try:
            import tensorrt as trt
            import pycuda.driver as cuda
            import pycuda.autoinit  # noqa: F401
            
            logger = trt.Logger(trt.Logger.WARNING)
            
            with open(self.model_path, 'rb') as f:
                runtime = trt.Runtime(logger)
                self.engine = runtime.deserialize_cuda_engine(f.read())
            
            self.context = self.engine.create_execution_context()
            self.use_tensorrt = True
            print(f"Loaded TensorRT engine: {self.model_path}")
            
        except ImportError:
            print("TensorRT not available, falling back to ONNX")
            # Try ONNX fallback
            onnx_path = self.model_path.replace('.engine', '.onnx')
            if Path(onnx_path).exists():
                self.model_path = onnx_path
                self._load_onnx()
            else:
                raise RuntimeError("Neither TensorRT nor ONNX model available")
    
    def _load_onnx(self):
        """Load ONNX model with ONNX Runtime."""
        try:
            import onnxruntime as ort
            
            # Prefer GPU execution
            providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
            self.session = ort.InferenceSession(self.model_path, providers=providers)
            self.use_tensorrt = False
            
            try:
                meta = self.session.get_modelmeta().custom_metadata_map
            except Exception:
                meta = None
            self._metadata_names = _parse_ultralytics_names(meta)

            # Get actual provider being used
            actual_provider = self.session.get_providers()[0]
            print(f"Loaded ONNX model: {self.model_path} (using {actual_provider})")
            
        except ImportError:
            raise RuntimeError("ONNX Runtime not available. Install with: pip install onnxruntime-gpu")
    
    def detect(self, rgb_frame: np.ndarray) -> list[tuple]:
        """
        Run YOLOv8 detection on an RGB frame.
        
        Args:
            rgb_frame: RGB image as numpy array (H, W, 3)
        
        Returns:
            List of raw detections: (label, confidence, bbox)
        """
        # Preprocess
        input_tensor = self._preprocess(rgb_frame)
        
        # Run inference
        if self.use_tensorrt:
            outputs = self._infer_tensorrt(input_tensor)
        else:
            outputs = self._infer_onnx(input_tensor)
        
        # Postprocess
        detections = self._postprocess(outputs, rgb_frame.shape)
        
        return detections
    
    def _preprocess(self, rgb_frame: np.ndarray) -> np.ndarray:
        """Preprocess image for YOLOv8 (resize to 640x640, normalize)."""
        import cv2
        
        # Resize to 640x640
        img = cv2.resize(rgb_frame, (640, 640))
        
        # Convert to float and normalize
        img = img.astype(np.float32) / 255.0
        
        # Transpose to CHW format
        img = img.transpose(2, 0, 1)
        
        # Add batch dimension
        img = np.expand_dims(img, axis=0)
        
        return np.ascontiguousarray(img)
    
    def _infer_tensorrt(self, input_tensor: np.ndarray) -> np.ndarray:
        """Run inference with TensorRT."""
        import pycuda.driver as cuda
        
        # Allocate buffers
        d_input = cuda.mem_alloc(input_tensor.nbytes)
        output_shape = (1, 84, 8400)  # stock YOLOv8n; the 9-class domain head is (1, 13, 8400)
        try:
            output_shape = tuple(self.engine.get_binding_shape(1))
        except Exception:
            pass
        output = np.empty(output_shape, dtype=np.float32)
        d_output = cuda.mem_alloc(output.nbytes)
        
        # Copy input to device
        cuda.memcpy_htod(d_input, input_tensor)
        
        # Run inference
        self.context.execute_v2([int(d_input), int(d_output)])
        
        # Copy output to host
        cuda.memcpy_dtoh(output, d_output)
        
        return output
    
    def _infer_onnx(self, input_tensor: np.ndarray) -> np.ndarray:
        """Run inference with ONNX Runtime."""
        input_name = self.session.get_inputs()[0].name
        outputs = self.session.run(None, {input_name: input_tensor})
        return outputs[0]
    
    def _postprocess(self, outputs: np.ndarray, original_shape: tuple) -> list[tuple]:
        """
        Postprocess YOLOv8 outputs to get detections.
        
        Args:
            outputs: Raw model outputs (1, 84, 8400) for YOLOv8n
            original_shape: Original image shape for coordinate scaling
        
        Returns:
            List of (label, confidence, bbox) tuples
        """
        # YOLOv8 output format: (1, 84, 8400)
        # 84 = 4 (bbox) + 80 (class scores)
        # 8400 = number of predictions
        
        predictions = outputs[0].T  # (8400, 4 + num_classes)
        if self.class_names is None or len(self.class_names) != predictions.shape[1] - 4:
            self.class_names = yolo_class_names(predictions.shape[1] - 4, self._metadata_names)
        
        # Extract boxes and scores
        boxes = predictions[:, :4]  # x_center, y_center, width, height
        scores = predictions[:, 4:]  # 80 class scores
        
        # Get max score and class for each prediction
        max_scores = np.max(scores, axis=1)
        class_ids = np.argmax(scores, axis=1)
        
        # Filter by confidence
        mask = max_scores > self.confidence_threshold
        boxes = boxes[mask]
        max_scores = max_scores[mask]
        class_ids = class_ids[mask]
        
        if len(boxes) == 0:
            return []
        
        # Convert from center format to corner format
        x_center, y_center, width, height = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
        x1 = x_center - width / 2
        y1 = y_center - height / 2
        x2 = x_center + width / 2
        y2 = y_center + height / 2
        
        # Scale coordinates to original image size
        orig_h, orig_w = original_shape[:2]
        scale_x = orig_w / 640
        scale_y = orig_h / 640
        
        x1 = (x1 * scale_x).astype(int)
        y1 = (y1 * scale_y).astype(int)
        x2 = (x2 * scale_x).astype(int)
        y2 = (y2 * scale_y).astype(int)
        
        # Apply NMS
        detections = []
        for i in range(len(boxes)):
            label = self.class_names[class_ids[i]]
            confidence = float(max_scores[i])
            bbox = (int(x1[i]), int(y1[i]), int(x2[i]), int(y2[i]))
            detections.append((label, confidence, bbox))
        
        # Simple NMS by removing overlapping boxes
        detections = self._nms(detections)
        
        return detections
    
    def _nms(self, detections: list, iou_threshold: float = 0.5) -> list:
        """Apply non-maximum suppression."""
        if not detections:
            return []
        
        # Sort by confidence
        detections = sorted(detections, key=lambda x: x[1], reverse=True)
        
        keep = []
        while detections:
            best = detections.pop(0)
            keep.append(best)
            
            # Remove overlapping detections of same class
            detections = [
                d for d in detections
                if d[0] != best[0] or self._iou(best[2], d[2]) < iou_threshold
            ]
        
        return keep
    
    def _iou(self, box1: tuple, box2: tuple) -> float:
        """Calculate intersection over union."""
        x1 = max(box1[0], box2[0])
        y1 = max(box1[1], box2[1])
        x2 = min(box1[2], box2[2])
        y2 = min(box1[3], box2[3])
        
        if x2 < x1 or y2 < y1:
            return 0.0
        
        intersection = (x2 - x1) * (y2 - y1)
        area1 = (box1[2] - box1[0]) * (box1[3] - box1[1])
        area2 = (box2[2] - box2[0]) * (box2[3] - box2[1])
        union = area1 + area2 - intersection

        return intersection / union if union > 0 else 0.0


class RfDetrDetector:
    """RF-DETR Nano (ONNX) fine-tuned on VisDrone, run with ONNX Runtime.

    Same `.detect(rgb_frame) -> [(label, confidence, bbox, raw_label)]` contract as
    TensorRTDetector (PerceptionService reads the first three fields and keeps the fourth).
    `infer()` returns the unrounded arrays the tracker and the evaluation scripts use.

    - Runs in the existing daemon: Python 3.8, numpy, cv2, onnxruntime. No torch.
    - Execution providers: TensorRT, then CUDA, then CPU, whichever this onnxruntime
      build has (JetPack's onnxruntime-gpu wheels ship the TensorRT provider).
    - Preprocessing follows rfdetr's own predict(): RGB in [0, 1], a plain bilinear resize
      to the square model input with no letterbox and no antialias (the checkpoint was
      trained with that resize), then ImageNet mean/std.
    - Postprocessing follows rfdetr's PostProcess: sigmoid over the (queries x classes)
      logits, the top 300 query/class pairs, boxes from normalised cx,cy,w,h to pixels.
      DETR outputs need no NMS.
    - Labels: VisDrone classes mapped onto the daemon's nouns (VISDRONE_TO_DAEMON).

    The weights are not in this repo (they were trained on VisDrone, whose terms have not
    been checked for redistribution). Put the ONNX file in drone/models with
    `setup_models.py --rfdetr-onnx <path>`.
    """

    DEFAULT_MODEL_NAMES = ('rfdetr_nano_visdrone.onnx',)
    MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    def __init__(self, model_path: str = None, confidence_threshold: float = 0.5,
                 class_names: Optional[list] = None, label_map: Optional[dict] = None,
                 num_select: int = 300, providers: Optional[list] = None):
        self.confidence_threshold = float(confidence_threshold)
        self.class_names = list(class_names) if class_names else list(VISDRONE_CLASSES)
        self.label_map = dict(VISDRONE_TO_DAEMON if label_map is None else label_map)
        self.num_select = int(num_select)
        self.model_path = model_path or self._find_model()
        self.session = None
        self._input_name = None
        self._input_hw = (640, 640)
        self._load(providers)

    @classmethod
    def _models_dir(cls) -> Path:
        return COMMON_DIR / 'models' if (COMMON_DIR / 'models').exists() else DRONE_DIR / 'models'

    def _find_model(self) -> str:
        models_dir = self._models_dir()
        for name in self.DEFAULT_MODEL_NAMES:
            p = models_dir / name
            if p.exists():
                return str(p)
        raise FileNotFoundError(
            f"No RF-DETR model found in {models_dir}. "
            "Run 'python setup_models.py --rfdetr-onnx <path/to/model.onnx>' to install one.")

    def _load(self, providers: Optional[list]) -> None:
        try:
            import onnxruntime as ort
        except ImportError:
            raise RuntimeError("ONNX Runtime not available. Install with: pip install onnxruntime-gpu")
        if providers is None:
            available = ort.get_available_providers()
            providers = [p for p in ('TensorrtExecutionProvider', 'CUDAExecutionProvider',
                                     'CPUExecutionProvider') if p in available]
        self.session = ort.InferenceSession(self.model_path, providers=providers)
        inp = self.session.get_inputs()[0]
        self._input_name = inp.name
        shape = inp.shape
        if len(shape) == 4 and isinstance(shape[2], int) and isinstance(shape[3], int):
            self._input_hw = (int(shape[2]), int(shape[3]))
        print(f"Loaded RF-DETR ONNX: {self.model_path} "
              f"(input {self._input_hw[1]}x{self._input_hw[0]}, using {self.session.get_providers()[0]})")

    def preprocess(self, rgb_frame: np.ndarray) -> np.ndarray:
        """(H, W, 3) uint8 RGB -> (1, 3, h, w) float32, normalised."""
        import cv2
        h, w = self._input_hw
        img = rgb_frame.astype(np.float32) * (1.0 / 255.0)
        img = cv2.resize(img, (w, h), interpolation=cv2.INTER_LINEAR)
        img = (img - self.MEAN) / self.STD
        return np.ascontiguousarray(img.transpose(2, 0, 1)[None])

    def _split_outputs(self, outputs: list):
        boxes = logits = None
        for o in outputs:
            if o.ndim == 3 and o.shape[-1] == 4 and boxes is None:
                boxes = o
            else:
                logits = o
        if boxes is None or logits is None:
            raise RuntimeError(f"unexpected RF-DETR outputs: {[o.shape for o in outputs]}")
        return boxes[0], logits[0]

    def postprocess(self, boxes: np.ndarray, logits: np.ndarray, image_hw: tuple,
                    threshold: Optional[float] = None):
        """Raw (Q, 4) cxcywh-normalised boxes and (Q, C) logits -> (xyxy[N, 4] px, score[N], class[N]).

        Rows are rfdetr's top-`num_select` query/class pairs, highest score first, then
        those at or below `threshold` are dropped. Class ids outside the class list (the
        extra logit an RF-DETR head carries) are dropped too.
        """
        thr = self.confidence_threshold if threshold is None else float(threshold)
        num_classes = logits.shape[1]
        prob = 1.0 / (1.0 + np.exp(-logits.astype(np.float32)))
        flat = prob.reshape(-1)
        k = min(self.num_select, flat.size)
        # descending score, ties by ascending flat index (rfdetr's stable argsort)
        order = np.argsort(-flat, kind='stable')[:k]
        scores = flat[order]
        q = order // num_classes
        cls = order % num_classes
        keep = (scores > thr) & (cls < len(self.class_names))
        scores, q, cls = scores[keep], q[keep], cls[keep]
        h, w = image_hw[:2]
        b = boxes[q].astype(np.float32)
        xyxy = np.stack([(b[:, 0] - 0.5 * b[:, 2]) * w, (b[:, 1] - 0.5 * b[:, 3]) * h,
                         (b[:, 0] + 0.5 * b[:, 2]) * w, (b[:, 1] + 0.5 * b[:, 3]) * h], 1)
        xyxy[:, [0, 2]] = np.clip(xyxy[:, [0, 2]], 0, w)
        xyxy[:, [1, 3]] = np.clip(xyxy[:, [1, 3]], 0, h)
        return xyxy.reshape(-1, 4), scores.astype(np.float32), cls.astype(np.int64)

    def run_model(self, rgb_frame: np.ndarray):
        """Raw model outputs (boxes (Q, 4), logits (Q, C)) for one frame."""
        outputs = self.session.run(None, {self._input_name: self.preprocess(rgb_frame)})
        return self._split_outputs(outputs)

    def infer(self, rgb_frame: np.ndarray, threshold: Optional[float] = None):
        """(xyxy[N, 4] float px, score[N], VisDrone class id[N]) above `threshold`."""
        boxes, logits = self.run_model(rgb_frame)
        return self.postprocess(boxes, logits, rgb_frame.shape, threshold)

    def label_for(self, class_id: int) -> tuple:
        """(daemon label, raw VisDrone label) for a class id."""
        raw = self.class_names[int(class_id)]
        return self.label_map.get(raw, raw), raw

    def detect(self, rgb_frame: np.ndarray) -> list[tuple]:
        xyxy, scores, cls = self.infer(rgb_frame)
        out = []
        for box, sc, c in zip(xyxy, scores, cls):
            label, raw = self.label_for(c)
            out.append((label, float(sc), tuple(int(round(v)) for v in box), raw))
        return out


# Default open-vocabulary target classes for outdoor/aerial survey use — a
# reasonable general starting vocabulary, not exhaustive. Extend at runtime
# via OpenVocabDetector.set_classes() for a specific mission's target (e.g. a
# COUNT action's target_object that isn't in this default list) without
# reloading model weights.
OPEN_VOCAB_DEFAULT_CLASSES = [
    'person', 'car', 'truck', 'bicycle', 'motorcycle', 'bus', 'boat',
    'animal', 'building', 'tree',
]


class OpenVocabDetector:
    """
    Open-vocabulary object detector (YOLO-World via the `ultralytics`
    package) — the SAME .detect(rgb_frame) -> [(label, confidence, bbox)]
    contract as TensorRTDetector (perception.py's PerceptionService.detect()
    calls whichever detector is loaded identically either way), so
    backends.py/reasoning_loop.py/SpatialMemory are completely unaffected by
    which one is actually in use. This is change D of the fixed-wing
    autonomy plan: TensorRTDetector's fixed 80/9-class head can't take an
    arbitrary noun from a free-form command ("count the generators"); this
    class can, via set_classes().

    STATUS: this class's own logic (postprocessing ultralytics' Results
    object into the shared (label, confidence, bbox) tuple shape) is
    verified against a mock model matching ultralytics' real Results API —
    it has NOT been run against real YOLO-World weights or benchmarked for
    latency in this dev session (that needs either the target Jetson Orin NX
    or a deliberate ~2GB+ local install of `ultralytics`+torch, neither of
    which happened here — this Mac isn't the real target platform anyway).
    Per the plan's M1, the actual model choice (this vs. Florence-2/
    GroundingDINO) and viability are decided by a real on-NX latency
    benchmark, not assumed by this code.
    """

    DEFAULT_MODEL_NAME = "yolov8s-worldv2.pt"  # ultralytics auto-downloads on first load

    def __init__(self, model_path: str = None, classes: list = None,
                 confidence_threshold: float = 0.35):
        self.confidence_threshold = confidence_threshold
        self.classes = list(classes) if classes else list(OPEN_VOCAB_DEFAULT_CLASSES)
        self._model = None
        self._load_model(model_path)

    def _load_model(self, model_path: str = None):
        from ultralytics import YOLO  # heavy (torch) import — deliberately lazy
        self._model = YOLO(model_path or self.DEFAULT_MODEL_NAME)
        self._model.set_classes(self.classes)

    def set_classes(self, classes: list) -> None:
        """Update the open-vocabulary target list at runtime without
        reloading model weights — the mechanism a mission's specific target
        (e.g. a COUNT action's target_object) becomes a real detection class."""
        self.classes = list(classes)
        if self._model is not None:
            self._model.set_classes(self.classes)

    def detect(self, rgb_frame: np.ndarray) -> list[tuple]:
        """Same contract as TensorRTDetector.detect(): [(label, confidence, bbox)]."""
        results = self._model.predict(rgb_frame, conf=self.confidence_threshold, verbose=False)
        return self._postprocess(results)

    def _postprocess(self, results) -> list[tuple]:
        """Convert ultralytics' Results list into the shared tuple shape.
        Split out from detect() so it's testable against a mock Results
        object without needing real model weights loaded (see this class's
        STATUS note)."""
        if not results:
            return []
        r = results[0]
        boxes = r.boxes
        if boxes is None or len(boxes) == 0:
            return []
        names = r.names  # class_id -> label, reflects set_classes()'s order
        detections = []
        for box in boxes:
            cls_id = int(box.cls[0])
            label = names[cls_id] if isinstance(names, dict) else names[int(cls_id)]
            confidence = float(box.conf[0])
            x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
            detections.append((label, confidence, (x1, y1, x2, y2)))
        return detections


def load_perception_config(path: Optional[Path] = None) -> dict:
    """The `perception:` section of config.yaml (next to this file on an aircraft), or {}.

    Keys (all optional; config.yaml.example documents them):
      detector: auto | yolo | rfdetr | open_vocab   (auto = open-vocab, then YOLO: unchanged)
      rfdetr: {model, confidence_threshold}
      tracking: {enabled, track_high_thresh, track_low_thresh, new_track_thresh, ...}
    """
    path = Path(path) if path is not None else COMMON_DIR / 'config.yaml'
    if not path.exists():
        return {}
    try:
        import yaml
        with open(path) as f:
            cfg = yaml.safe_load(f) or {}
    except Exception as e:
        print(f"perception: could not read {path} ({e}); using defaults")
        return {}
    section = cfg.get('perception') or {}
    return section if isinstance(section, dict) else {}


class PerceptionService:
    """
    High-level perception service combining detection and distance estimation.
    
    Provides both structured detections and natural language descriptions
    for the on-device reasoning LLM.
    """
    
    def __init__(self, confidence_threshold: float = 0.5, prefer_open_vocab: bool = True,
                 config: Optional[dict] = None):
        """
        Initialize perception service.

        Args:
            confidence_threshold: Minimum confidence for detections
            prefer_open_vocab: Try OpenVocabDetector (change D) first — needed
                for a free-form command's arbitrary target noun to become a
                real detection class. Falls back to the fixed-class
                TensorRTDetector (domain/COCO YOLO) if `ultralytics` isn't
                installed or its weights aren't available, so this is safe to
                leave True even where open-vocab hasn't been set up yet (e.g.
                this dev machine — see OpenVocabDetector's STATUS docstring).
        """
        self.config = load_perception_config() if config is None else dict(config)
        self.detector = None
        self.distance_estimator = DistanceEstimator()
        self.confidence_threshold = float(self.config.get('confidence_threshold', confidence_threshold))
        self.detector_kind = str(self.config.get('detector', 'auto') or 'auto').lower()
        if self.detector_kind == 'open_vocab':
            prefer_open_vocab = True
        elif self.detector_kind != 'auto':
            prefer_open_vocab = False
        self.prefer_open_vocab = prefer_open_vocab
        self._camera = None
        self._last_detections = []
        self._last_detection_time = 0
        if self.detector_kind == 'rfdetr':
            rf = self.config.get('rfdetr') or {}
            if 'confidence_threshold' in rf:
                self.confidence_threshold = float(rf['confidence_threshold'])
        self.tracker = None
        # The detector itself runs at this threshold. With tracking on it is lowered to
        # the tracker's low-score floor: ByteTrack's second stage needs the weak boxes
        # that keep an occluded object's track alive. detect() still returns only boxes
        # at or above confidence_threshold, plus any box that is on a confirmed track.
        self.detector_threshold = self.confidence_threshold
        tracking = self.config.get('tracking') or {}
        if tracking.get('enabled'):
            from mot_tracker import BotSortTracker, TrackerConfig
            self.tracker = BotSortTracker(TrackerConfig.from_dict(tracking))
            self.detector_threshold = min(self.confidence_threshold,
                                          self.tracker.cfg.track_low_thresh)

    def _get_detector(self):
        """Lazy-load detector — OpenVocabDetector first if preferred and
        available, else the fixed-class TensorRTDetector."""
        if self.detector is None:
            if self.detector_kind == 'rfdetr':
                rf = self.config.get('rfdetr') or {}
                model = rf.get('model')
                if model and not Path(model).is_absolute():
                    model = str(COMMON_DIR / model)
                try:
                    self.detector = RfDetrDetector(
                        model_path=model, confidence_threshold=self.detector_threshold)
                except Exception as e:
                    # Configured but not installed: say so and keep detecting with the
                    # fixed-class YOLO rather than flying blind.
                    print(f"RF-DETR detector unavailable ({e}), falling back to fixed-class detector")
            if self.detector is None and self.prefer_open_vocab:
                try:
                    self.detector = OpenVocabDetector()
                    print(f"Loaded open-vocabulary detector "
                          f"(classes: {self.detector.classes})")
                except Exception as e:
                    # ImportError (ultralytics not installed) or a weights-
                    # download/load failure — either way, fall through to the
                    # fixed-class detector rather than disable detection
                    # entirely (open-vocab is preferred, not required).
                    print(f"Open-vocabulary detector unavailable ({e}), "
                          f"falling back to fixed-class detector")
            if self.detector is None:
                try:
                    self.detector = TensorRTDetector(
                        confidence_threshold=self.detector_threshold
                    )
                except FileNotFoundError as e:
                    print(f"Warning: {e}")
                    print("Object detection disabled - no model available")
                    return None
        return self.detector
    
    def _get_camera(self):
        """Get camera instance."""
        if self._camera is None:
            from camera.common.auto import get_camera
            self._camera = get_camera(enable_depth=False)
            if self._camera:
                self._camera.start()
        return self._camera
    
    def detect(
        self,
        rgb_frame: np.ndarray,
        depth: np.ndarray = None,
        intrinsics: dict = None,
        pose: dict = None,
    ) -> list[Detection]:
        """
        Run detection on an RGB frame.

        Args:
            rgb_frame: RGB image as numpy array (H, W, 3)
            depth: optional aligned depth map (H, W) uint16 mm, logged for training only
            intrinsics: optional camera intrinsics dict, logged for training only
            pose: optional vehicle pose dict, logged for training only

        Returns:
            List of Detection objects with distances and directions
        """
        detector = self._get_detector()
        if detector is None:
            return []
        
        raw_detections = detector.detect(rgb_frame)
        track_ids = self._track(raw_detections, rgb_frame)

        detections = []
        for i, r in enumerate(raw_detections):
            label, confidence, bbox = r[0], r[1], r[2]
            raw_label = r[3] if len(r) > 3 else None
            distance_m = self.distance_estimator.estimate(
                label, bbox, rgb_frame.shape
            )
            direction_deg = self.distance_estimator.estimate_direction(
                bbox, rgb_frame.shape[1]
            )

            detections.append(Detection(
                label=label,
                confidence=confidence,
                bbox=bbox,
                distance_m=distance_m,
                direction_deg=direction_deg,
                track_id=track_ids[i],
                raw_label=raw_label,
            ))
        if self.tracker is not None:
            detections = [d for d in detections
                          if d.confidence >= self.confidence_threshold or d.track_id is not None]
        
        # Sort by distance
        detections.sort(key=lambda d: d.distance_m)
        
        self._last_detections = detections
        self._last_detection_time = time.time()

        # Optional training-data capture (no-op unless a recorder is enabled).
        from data_recorder import get_default
        recorder = get_default()
        if recorder.enabled:
            recorder.record_detection(
                rgb_frame, detections, depth=depth, intrinsics=intrinsics, pose=pose
            )

        return detections
    
    def _track(self, raw_detections: list, rgb_frame: np.ndarray) -> list:
        """Track ids for `raw_detections` (None where a box is not on a confirmed track).

        Labels are kept apart: the tracker associates class-agnostically, so its class ids
        here are just indices into this frame's label list.
        """
        ids = [None] * len(raw_detections)
        if self.tracker is None:
            return ids
        if raw_detections:
            xyxy = np.array([r[2] for r in raw_detections], dtype=float).reshape(-1, 4)
            scores = np.array([r[1] for r in raw_detections], dtype=float)
        else:
            xyxy, scores = np.zeros((0, 4)), np.zeros(0)
        classes = np.zeros(len(scores), dtype=int)
        for t in self.tracker.update(xyxy, scores, classes, rgb_frame):
            if 0 <= t.det_index < len(ids):
                ids[t.det_index] = int(t.track_id)
        return ids

    def detect_from_camera(self) -> list[Detection]:
        """
        Capture frame from camera and run detection.
        
        Returns:
            List of Detection objects
        """
        camera = self._get_camera()
        if camera is None:
            print("Warning: No camera available")
            return []
        
        frame = camera.get_frame(timeout_ms=2000)
        if frame is None or frame.rgb is None:
            print("Warning: Failed to capture frame")
            return []
        
        return self.detect(frame.rgb)
    
    def get_scene_description(self) -> str:
        """
        Generate natural language description of current view for LLM.
        
        Returns:
            Human-readable description of detected objects
        """
        detections = self.detect_from_camera()
        
        if not detections:
            return "I see an open area with no notable objects."
        
        desc_lines = ["Objects in view:"]
        for d in detections:
            direction_str = self._direction_to_text(d.direction_deg)
            desc_lines.append(
                f"- {d.label} ({d.distance_m:.1f}m {direction_str}, {d.confidence:.0%} confident)"
            )
        
        return "\n".join(desc_lines)
    
    def _direction_to_text(self, deg: float) -> str:
        """Convert direction in degrees to human-readable text."""
        if abs(deg) < 10:
            return "ahead"
        elif deg < -30:
            return "to the left"
        elif deg < -10:
            return "slightly left"
        elif deg > 30:
            return "to the right"
        elif deg > 10:
            return "slightly right"
        else:
            return "ahead"
    
    def find_nearest(self, class_name: str) -> Optional[Detection]:
        """
        Find the nearest object of a specific class.
        
        Args:
            class_name: Object class to find (e.g., 'person', 'door', 'car')
        
        Returns:
            Detection if found, None otherwise
        """
        detections = self.detect_from_camera()
        matches = [d for d in detections if d.label == class_name]
        
        if not matches:
            return None
        
        return min(matches, key=lambda d: d.distance_m)
    
    def get_last_detections(self) -> list[Detection]:
        """Get detections from the last detect() call."""
        return self._last_detections

    def get_current_frame(self):
        """Capture and return the current camera frame (RGB numpy array), or None.

        Public counterpart to detect_from_camera()'s internal capture step — added
        so callers (e.g. backends.HardwareBackend) can grab a frame once and pass it
        to both detect() and a VLM without capturing twice.
        """
        camera = self._get_camera()
        if camera is None:
            return None
        frame = camera.get_frame(timeout_ms=2000)
        if frame is None or frame.rgb is None:
            return None
        return frame.rgb
    
    def release(self):
        """Release camera resources."""
        if self._camera is not None:
            self._camera.stop()
            self._camera = None


# Convenience function for quick testing
def test_perception():
    """Test perception service with live camera."""
    print("Testing perception service...")
    
    service = PerceptionService()
    
    try:
        print("\nCapturing and analyzing frame...")
        description = service.get_scene_description()
        print(description)
        
        detections = service.get_last_detections()
        print(f"\nFound {len(detections)} objects:")
        for d in detections:
            print(f"  {d.to_dict()}")
        
    finally:
        service.release()
        print("\nPerception test complete.")


if __name__ == "__main__":
    test_perception()
