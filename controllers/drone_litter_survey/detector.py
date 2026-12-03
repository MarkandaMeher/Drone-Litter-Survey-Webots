"""
Computer Vision Litter Detector for Webots Aerial Drone Camera Frames.

Supports:
1. 'cv' (default): Multi-class HSV + morphological + geometric shape/area detector
   using OpenCV if installed, or pure NumPy + SciPy ndimage fallback.
2. 'yolo': Optional Ultralytics YOLOv8 detector if weights are provided.
3. 'recognition': Webots Camera Recognition API detector.
4. 'hybrid': Runs 'cv' for detections and also reads Webots Recognition objects
   purely as ground truth for live accuracy benchmarking.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import numpy as np

try:
    import cv2  # type: ignore
    HAS_CV2 = True
except ImportError:
    cv2 = None
    HAS_CV2 = False

from scipy import ndimage  # type: ignore


LITTER_CLASSES = (
    "plastic_bottle",
    "aluminum_can",
    "plastic_bag",
    "cardboard_box",
    "coffee_cup",
)

CLASS_COLORS_RGB: Dict[str, Tuple[int, int, int]] = {
    "plastic_bottle": (30, 158, 242),
    "aluminum_can": (225, 45, 50),
    "plastic_bag": (235, 64, 184),
    "cardboard_box": (175, 110, 42),
    "coffee_cup": (245, 130, 25),
}


@dataclass
class Detection:
    """Single 2D object detection in image pixel coordinates."""
    cls: str
    confidence: float
    x1: int
    y1: int
    x2: int
    y2: int
    area_px: int
    source: str = "cv"

    @property
    def center(self) -> Tuple[float, float]:
        return ((self.x1 + self.x2) * 0.5, (self.y1 + self.y2) * 0.5)

    @property
    def width(self) -> int:
        return max(1, self.x2 - self.x1)

    @property
    def height(self) -> int:
        return max(1, self.y2 - self.y1)


def raw_bgra_to_rgb(raw_bytes: bytes, width: int, height: int) -> np.ndarray:
    """Convert Webots BGRA camera byte buffer into an (H, W, 3) uint8 RGB array."""
    bgra = np.frombuffer(raw_bytes, dtype=np.uint8).reshape((height, width, 4))
    return bgra[:, :, [2, 1, 0]].copy()


def rgb_to_hsv_np(rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Vectorized RGB -> HSV conversion.
    Returns:
        H in [0, 360), S in [0, 1], V in [0, 1] as float32 arrays.
    """
    arr = rgb.astype(np.float32) / 255.0
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nz = delta > 1e-6
    mask_r = nz & (cmax == r)
    mask_g = nz & (cmax == g)
    mask_b = nz & (cmax == b)

    h[mask_r] = (60.0 * (((g[mask_r] - b[mask_r]) / delta[mask_r]) % 6.0))
    h[mask_g] = (60.0 * (((b[mask_g] - r[mask_g]) / delta[mask_g]) + 2.0))
    h[mask_b] = (60.0 * (((r[mask_b] - g[mask_b]) / delta[mask_b]) + 4.0))
    h = np.mod(h, 360.0)

    s = np.where(cmax > 1e-6, delta / np.maximum(cmax, 1e-6), 0.0)
    v = cmax
    return h, s, v


def _morph_clean(mask: np.ndarray, close_iter: int = 1, open_iter: int = 1) -> np.ndarray:
    """Apply binary morphological opening and closing to suppress speckles and fill gaps."""
    if HAS_CV2:
        k3 = np.ones((3, 3), dtype=np.uint8)
        m = mask.astype(np.uint8)
        if open_iter > 0:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3, iterations=open_iter)
        if close_iter > 0:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k3, iterations=close_iter)
        return m > 0

    m = mask.astype(bool)
    struct = np.ones((3, 3), dtype=bool)
    if open_iter > 0:
        m = ndimage.binary_opening(m, structure=struct, iterations=open_iter)
    if close_iter > 0:
        m = ndimage.binary_closing(m, structure=struct, iterations=close_iter)
    return m


def _extract_components(
    mask: np.ndarray,
    cls_name: str,
    min_area: int,
    max_area: int,
    min_aspect: float = 0.18,
    max_aspect: float = 5.5,
    base_conf: float = 0.80,
) -> List[Detection]:
    """Extract connected components from a binary mask and filter by geometry."""
    if not np.any(mask):
        return []

    detections: List[Detection] = []
    if HAS_CV2:
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask.astype(np.uint8), connectivity=8
        )
        for idx in range(1, num_labels):
            x = int(stats[idx, cv2.CC_STAT_LEFT])
            y = int(stats[idx, cv2.CC_STAT_TOP])
            w = int(stats[idx, cv2.CC_STAT_WIDTH])
            h = int(stats[idx, cv2.CC_STAT_HEIGHT])
            area = int(stats[idx, cv2.CC_STAT_AREA])
            det = _score_component(
                x, y, x + w, y + h, area, cls_name,
                min_area, max_area, min_aspect, max_aspect, base_conf
            )
            if det is not None:
                detections.append(det)
    else:
        labeled, num_features = ndimage.label(mask, structure=np.ones((3, 3), dtype=bool))
        if num_features == 0:
            return []
        slices = ndimage.find_objects(labeled)
        for idx, sl in enumerate(slices, start=1):
            if sl is None:
                continue
            ys, xs = sl
            y1, y2 = int(ys.start), int(ys.stop)
            x1, x2 = int(xs.start), int(xs.stop)
            area = int(np.sum(labeled[sl] == idx))
            det = _score_component(
                x1, y1, x2, y2, area, cls_name,
                min_area, max_area, min_aspect, max_aspect, base_conf
            )
            if det is not None:
                detections.append(det)

    return detections


def _score_component(
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    area: int,
    cls_name: str,
    min_area: int,
    max_area: int,
    min_aspect: float,
    max_aspect: float,
    base_conf: float,
) -> Optional[Detection]:
    if area < min_area or area > max_area:
        return None
    w = max(1, x2 - x1)
    h = max(1, y2 - y1)
    aspect = w / float(h)
    if aspect < min_aspect or aspect > max_aspect:
        return None

    fill_ratio = area / float(w * h)
    if fill_ratio < 0.22:
        return None

    # Prefer compact/solid litter shapes over thin background artifacts
    conf = min(0.98, max(0.45, base_conf * 0.75 + fill_ratio * 0.25))
    return Detection(
        cls=cls_name,
        confidence=round(float(conf), 3),
        x1=x1,
        y1=y1,
        x2=x2,
        y2=y2,
        area_px=area,
        source="cv",
    )


def _iou(a: Detection, b: Detection) -> float:
    ix1 = max(a.x1, b.x1)
    iy1 = max(a.y1, b.y1)
    ix2 = min(a.x2, b.x2)
    iy2 = min(a.y2, b.y2)
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    union = a.width * a.height + b.width * b.height - inter
    return inter / float(max(1, union))


def nms_detections(detections: List[Detection], iou_thresh: float = 0.35) -> List[Detection]:
    """Suppress overlapping detections across classes, keeping highest confidence."""
    ordered = sorted(detections, key=lambda d: (d.confidence, d.area_px), reverse=True)
    kept: List[Detection] = []
    for cand in ordered:
        if all(_iou(cand, prev) < iou_thresh for prev in kept):
            kept.append(cand)
    return kept


class LitterDetector:
    """
    Aerial litter object detector supporting CV segmentation, YOLOv8, and Webots Recognition.
    """

    def __init__(
        self,
        mode: str = "hybrid",
        yolo_weights: Optional[str] = None,
        altitude_m: float = 8.0,
    ) -> None:
        self.mode = mode.lower()
        self.altitude_m = altitude_m
        self._yolo = None

        if self.mode == "yolo" and yolo_weights:
            try:
                from ultralytics import YOLO  # type: ignore
                self._yolo = YOLO(yolo_weights)
            except Exception as exc:
                print(f"[LitterDetector] Failed to load YOLO ({exc}); falling back to 'cv'.")
                self.mode = "cv"

    def detect(self, rgb: np.ndarray, altitude_m: Optional[float] = None) -> List[Detection]:
        """Run object detection on an (H, W, 3) RGB image."""
        alt = altitude_m if altitude_m is not None else self.altitude_m
        if self.mode == "yolo" and self._yolo is not None:
            return self._detect_yolo(rgb)
        return self._detect_cv(rgb, alt)

    def _detect_yolo(self, rgb: np.ndarray) -> List[Detection]:
        results = self._yolo.predict(rgb, verbose=False, conf=0.35)
        out: List[Detection] = []
        for res in results:
            names = res.names
            for box in res.boxes:
                x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                cls_id = int(box.cls[0].item())
                conf = float(box.conf[0].item())
                cls_name = str(names.get(cls_id, f"class_{cls_id}"))
                out.append(
                    Detection(
                        cls=cls_name,
                        confidence=round(conf, 3),
                        x1=x1,
                        y1=y1,
                        x2=x2,
                        y2=y2,
                        area_px=max(1, (x2 - x1) * (y2 - y1)),
                        source="yolo",
                    )
                )
        return nms_detections(out)

    def _detect_cv(self, rgb: np.ndarray, altitude_m: float) -> List[Detection]:
        """
        Multi-class HSV + morphological + geometric-scale object detector.
        Area bounds dynamically scale with drone altitude squared so items remain
        detectable at 5-12 m while rejecting large park/beach structures (towels, benches, ocean).
        """
        h_img, w_img = rgb.shape[:2]
        scale = (8.0 / max(3.0, altitude_m)) ** 2
        min_small = max(16, int(35 * scale))
        min_med = max(35, int(75 * scale))
        max_litter = int(3800 * scale)

        h, s, v = rgb_to_hsv_np(rgb)

        # Do NOT clip pixels before connectedComponents so edge-touching large objects
        # (towels, ocean, boardwalk) still touch the frame border and get rejected below.
        # 1. Plastic bottle (vivid cyan-blue body; exclude huge blue ocean/towel by max_area + border)
        bottle_mask = (
            (h >= 188.0) & (h <= 232.0)
            & (s >= 0.42) & (v >= 0.36)
        )
        bottle_mask = _morph_clean(bottle_mask, close_iter=2, open_iter=0)

        # 2. Aluminum can (red metallic cylinder; avoid open_iter=1 erasing thin 5px cans)
        can_mask = (
            ((h <= 14.0) | (h >= 342.0))
            & (s >= 0.50) & (v >= 0.30)
        )
        can_mask = _morph_clean(can_mask, close_iter=1, open_iter=0)

        # 3. Plastic bag (bright white + magenta stripe / crumpled white film)
        bag_magenta = (
            (h >= 295.0) & (h <= 340.0)
            & (s >= 0.35) & (v >= 0.45)
        )
        bag_white = (s <= 0.14) & (v >= 0.87)
        if np.any(bag_magenta):
            dilated_mag = ndimage.binary_dilation(bag_magenta, iterations=6)
            bag_mask = _morph_clean(bag_magenta | (bag_white & dilated_mag), close_iter=2, open_iter=1)
        else:
            bag_mask = _morph_clean(bag_magenta, close_iter=2, open_iter=1)

        # 4. Coffee cup (bright orange cup, separated from larger cardboard box by area <= 175*scale)
        # Note: Webots PBR linear->sRGB gamma shifts orange hue up to ~38-40 deg.
        cup_orange = (
            (h >= 14.0) & (h <= 42.0)
            & (s >= 0.56) & (v >= 0.55)
        )
        cup_mask = _morph_clean(cup_orange, close_iter=1, open_iter=0)

        # 5. Cardboard box (warm medium brown carton, larger area >= 176*scale)
        box_mask = (
            (h >= 18.0) & (h <= 42.0)
            & (s >= 0.48) & (s <= 0.78)
            & (v >= 0.24) & (v <= 0.88)
        )
        box_mask = _morph_clean(box_mask, close_iter=2, open_iter=1)

        cup_max = max(240, int(380 * scale))
        box_min = max(245, int(385 * scale))

        detections: List[Detection] = []
        detections.extend(_extract_components(bottle_mask, "plastic_bottle", min_small, max_litter, 0.18, 5.5, 0.86))
        detections.extend(_extract_components(can_mask, "aluminum_can", max(14, min_small - 10), max_litter, 0.22, 4.5, 0.84))
        detections.extend(_extract_components(bag_mask, "plastic_bag", min_med, max_litter, 0.30, 3.5, 0.88))
        detections.extend(_extract_components(cup_mask, "coffee_cup", max(14, min_small - 8), cup_max, 0.30, 3.5, 0.83))
        detections.extend(_extract_components(box_mask, "cardboard_box", box_min, max_litter, 0.35, 3.0, 0.85))

        # Reject any detection clipped by the outer 12px frame border (prevents false positives
        # when large objects like beach towels or ocean water enter/exit the camera frame).
        margin = 12
        detections = [
            d for d in detections
            if d.x1 > margin and d.y1 > margin and d.x2 < (w_img - margin) and d.y2 < (h_img - margin)
        ]

        return nms_detections(detections, iou_thresh=0.35)

    @staticmethod
    def from_webots_recognition(camera) -> List[Detection]:
        """Read Webots built-in CameraRecognitionObject list into Detection instances."""
        out: List[Detection] = []
        for obj in camera.getRecognitionObjects():
            model_name = obj.getModel() if hasattr(obj, "getModel") else obj.get_model()
            if model_name not in LITTER_CLASSES:
                continue
            pos = obj.getPositionOnImage() if hasattr(obj, "getPositionOnImage") else obj.get_position_on_image()
            size = obj.getSizeOnImage() if hasattr(obj, "getSizeOnImage") else obj.get_size_on_image()
            cx, cy = float(pos[0]), float(pos[1])
            w, h = max(2.0, float(size[0])), max(2.0, float(size[1]))
            x1 = int(round(cx - w * 0.5))
            y1 = int(round(cy - h * 0.5))
            x2 = int(round(cx + w * 0.5))
            y2 = int(round(cy + h * 0.5))
            out.append(
                Detection(
                    cls=model_name,
                    confidence=1.0,
                    x1=x1,
                    y1=y1,
                    x2=x2,
                    y2=y2,
                    area_px=int(w * h),
                    source="recognition",
                )
            )
        return out
