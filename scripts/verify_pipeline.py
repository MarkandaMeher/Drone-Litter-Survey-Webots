"""
Offline Validation & End-to-End Pipeline Test for the Drone Litter Survey Project.

1. Validates syntax, braces, headers, rotation axes, and EXTERNPROTO references
   in worlds/beach_park_survey.wbt and all protos/*.proto files.
2. Parses the 20 ground-truth litter objects from the world file.
3. Simulates a full aerial survey flight over a rendered 2D/3D ground scene
   using the exact LitterDetector + WasteMapper projection & clustering pipeline,
   and verifies precision, recall, localization accuracy, and all output files.
"""

from __future__ import annotations

import math
import os
import re
import sys
import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CTRL_DIR = os.path.join(ROOT, "controllers", "drone_litter_survey")
sys.path.insert(0, CTRL_DIR)

from detector import LitterDetector  # noqa: E402
from mapper import WasteMapper, _rot_x, _rot_y, _rot_z  # noqa: E402


LITTER_PROTO_MAP = {
    "LitterBottle": "plastic_bottle",
    "LitterCan": "aluminum_can",
    "LitterBag": "plastic_bag",
    "LitterBox": "cardboard_box",
    "LitterCup": "coffee_cup",
}


def check_balanced_delimiters(text: str, label: str) -> None:
    stack = []
    pairs = {"{": "}", "[": "]"}
    closing = {"}": "{", "]": "["}
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.split("#", 1)[0]
        for ch in line:
            if ch in pairs:
                stack.append((ch, line_no))
            elif ch in closing:
                if not stack or stack[-1][0] != closing[ch]:
                    raise AssertionError(f"{label}:{line_no} unmatched '{ch}'")
                stack.pop()
    if stack:
        ch, ln = stack[-1]
        raise AssertionError(f"{label}:{ln} unclosed '{ch}'")


def validate_world_and_protos() -> list[dict]:
    protos_dir = os.path.join(ROOT, "protos")
    proto_files = sorted(f for f in os.listdir(protos_dir) if f.endswith(".proto"))
    assert len(proto_files) == 5, f"Expected 5 PROTO files, found {proto_files}"

    for pf in proto_files:
        p = os.path.join(protos_dir, pf)
        with open(p, "r", encoding="utf-8") as f:
            txt = f.read()
        assert txt.startswith("#VRML_SIM R2025a utf8"), f"{pf} missing VRML header"
        check_balanced_delimiters(txt, pf)
        assert "recognitionColors" in txt, f"{pf} missing recognitionColors"

    wbt_path = os.path.join(ROOT, "worlds", "beach_park_survey.wbt")
    with open(wbt_path, "r", encoding="utf-8") as f:
        wbt = f.read()

    assert wbt.startswith("#VRML_SIM R2025a utf8"), "World file missing VRML header"
    check_balanced_delimiters(wbt, "beach_park_survey.wbt")
    assert 'controller "drone_litter_survey"' in wbt

    # Check every local EXTERNPROTO exists on disk
    for rel in re.findall(r'EXTERNPROTO\s+"(\.\./protos/[^"]+)"', wbt):
        resolved = os.path.normpath(os.path.join(ROOT, "worlds", rel))
        assert os.path.isfile(resolved), f"Missing EXTERNPROTO target: {resolved}"

    # Check all rotation axes are normalized
    for m in re.finditer(r"rotation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)", wbt):
        rx, ry, rz = float(m.group(1)), float(m.group(2)), float(m.group(3))
        norm = math.sqrt(rx * rx + ry * ry + rz * rz)
        assert abs(norm - 1.0) < 0.02, f"Non-unit rotation axis ({rx}, {ry}, {rz}) norm={norm:.3f}"

    # Extract ground-truth litter placements
    gt_items = []
    pattern = re.compile(
        r"(LitterBottle|LitterCan|LitterBag|LitterBox|LitterCup)\s*\{([^}]*)\}",
        re.DOTALL,
    )
    for m in pattern.finditer(wbt):
        proto_name, body = m.group(1), m.group(2)
        t_m = re.search(r"translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)", body)
        n_m = re.search(r'name\s+"([^"]+)"', body)
        assert t_m and n_m, f"Incomplete litter node: {proto_name}"
        gt_items.append({
            "cls": LITTER_PROTO_MAP[proto_name],
            "x": float(t_m.group(1)),
            "y": float(t_m.group(2)),
            "z": float(t_m.group(3)),
            "name": n_m.group(1),
        })

    assert len(gt_items) == 20, f"Expected 20 litter items, found {len(gt_items)}"
    return gt_items


def render_synthetic_camera_frame(
    gt_items: list[dict],
    drone_xyz: tuple[float, float, float],
    drone_rpy: tuple[float, float, float],
    gimbal_pitch: float,
    img_w: int = 640,
    img_h: int = 480,
    fov_rad: float = 1.0,
) -> np.ndarray:
    """
    Render a realistic top-down perspective camera image from the exact 3D camera pose,
    including terrain zones, beach towels (distractors), benches, and all 5 litter classes.
    """
    fx = (img_w * 0.5) / math.tan(fov_rad * 0.5)
    fy = fx
    cx = (img_w - 1) * 0.5
    cy = (img_h - 1) * 0.5

    roll, pitch, yaw = drone_rpy
    r_wb = _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)
    r_wc = r_wb @ _rot_y(gimbal_pitch)
    cam_pos = np.array(drone_xyz, dtype=np.float64) + r_wb @ np.array([0.10, 0.0, -0.04])

    # Vectorized ground-plane raycast for background terrain
    uu, vv = np.meshgrid(np.arange(img_w, dtype=np.float64), np.arange(img_h, dtype=np.float64))
    dx = np.ones_like(uu)
    dy = -(uu - cx) / fx
    dz = -(vv - cy) / fy
    norms = np.sqrt(dx * dx + dy * dy + dz * dz)
    dirs_cam = np.stack([dx / norms, dy / norms, dz / norms], axis=-1)
    dirs_world = dirs_cam @ r_wc.T

    t = (0.0 - cam_pos[2]) / np.minimum(dirs_world[:, :, 2], -0.05)
    gx = cam_pos[0] + t * dirs_world[:, :, 0]
    gy = cam_pos[1] + t * dirs_world[:, :, 1]

    # Terrain colors matching Webots SandyGround, Grass, Boardwalk, Ocean
    img = np.zeros((img_h, img_w, 3), dtype=np.uint8)
    ocean = gy < -15.0
    beach = (gy >= -15.0) & (gy < -0.8)
    boardwalk = (gy >= -0.8) & (gy <= 0.8)
    park = gy > 0.8

    rng = np.random.default_rng(42)
    noise = rng.integers(-6, 7, size=(img_h, img_w, 3))

    img[ocean] = [20, 112, 173]
    img[beach] = [218, 198, 152]
    img[boardwalk] = [132, 99, 69]
    img[park] = [92, 148, 68]
    img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    pil_img = Image.fromarray(img)
    draw = ImageDraw.Draw(pil_img)

    def world_to_px(wx: float, wy: float, wz: float = 0.04):
        rel = np.array([wx, wy, wz]) - cam_pos
        pc = r_wc.T @ rel
        if pc[0] <= 0.5:
            return None
        u = cx - fx * (pc[1] / pc[0])
        v = cy - fy * (pc[2] / pc[0])
        return (u, v, pc[0])

    # Draw non-litter distractors (beach towels + benches) to ensure detector ignores them
    for tx, ty in [(-8.0, -9.5), (9.0, -9.0)]:
        p = world_to_px(tx, ty, 0.02)
        if p and -60 <= p[0] <= img_w + 60 and -60 <= p[1] <= img_h + 60:
            pw = fx * 1.9 / p[2]
            ph = fx * 1.05 / p[2]
            col = (235, 82, 82) if tx < 0 else (46, 148, 217)
            draw.rectangle([p[0] - pw / 2, p[1] - ph / 2, p[0] + pw / 2, p[1] + ph / 2], fill=col)

    for bx in (-10.5, 1.5, 11.5):
        p = world_to_px(bx, 1.6, 0.4)
        if p and -60 <= p[0] <= img_w + 60 and -60 <= p[1] <= img_h + 60:
            pw = fx * 1.6 / p[2]
            ph = fx * 0.6 / p[2]
            draw.rectangle([p[0] - pw / 2, p[1] - ph / 2, p[0] + pw / 2, p[1] + ph / 2], fill=(120, 82, 48))

    # Draw litter objects matching enlarged PROTO dimensions and PBR base colors
    specs = {
        "plastic_bottle": (0.44, 0.14, (30, 158, 242), (242, 247, 255)),
        "aluminum_can": (0.25, 0.13, (224, 31, 38), (210, 214, 220)),
        "plastic_bag": (0.52, 0.42, (245, 245, 250), (235, 64, 184)),
        "cardboard_box": (0.54, 0.38, (148, 92, 36), (217, 184, 115)),
        "coffee_cup": (0.23, 0.16, (242, 122, 20), (245, 245, 245)),
    }

    for item in gt_items:
        p = world_to_px(item["x"], item["y"], item["z"])
        if not p:
            continue
        u, v, dist = p
        if not (-25 <= u <= img_w + 25 and -25 <= v <= img_h + 25):
            continue
        w_m, h_m, main_col, accent_col = specs[item["cls"]]
        pw = max(4.0, fx * w_m / dist)
        ph = max(4.0, fx * h_m / dist)
        x1, y1 = u - pw * 0.5, v - ph * 0.5
        x2, y2 = u + pw * 0.5, v + ph * 0.5
        draw.rectangle([x1, y1, x2, y2], fill=main_col)
        # Accent stripe / label / lid
        draw.rectangle(
            [u - pw * 0.22, v - ph * 0.25, u + pw * 0.22, v + ph * 0.25],
            fill=accent_col,
        )

    return np.array(pil_img)


def run_offline_survey_test(gt_items: list[dict]) -> None:
    from drone_litter_survey import SURVEY_WAYPOINTS, SURVEY_ALTITUDE_M, GIMBAL_TARGET_PITCH

    detector = LitterDetector(mode="cv", altitude_m=SURVEY_ALTITUDE_M)
    mapper = WasteMapper(cluster_radius_m=1.25, min_observations=3)

    output_dir = os.path.join(ROOT, "output")
    frames_dir = os.path.join(output_dir, "frames")
    # Clean old test frames
    if os.path.isdir(frames_dir):
        for fn in os.listdir(frames_dir):
            if fn.endswith(".png"):
                os.remove(os.path.join(frames_dir, fn))

    # Build interpolated flight path across SURVEY_WAYPOINTS
    pts = [(-18.0, -12.0)] + list(SURVEY_WAYPOINTS)
    flight_path = []
    sim_time = 2.0
    dt = 0.25
    cruise_speed = 2.2

    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        steps = max(2, int(seg_len / (cruise_speed * dt)))
        for s in range(steps):
            alpha = s / float(steps)
            x = x0 + alpha * (x1 - x0)
            y = y0 + alpha * (y1 - y0)
            z = SURVEY_ALTITUDE_M
            roll = 0.02 * math.sin(sim_time)
            pitch = 0.03
            drone_xyz = (x, y, z)
            drone_rpy = (roll, pitch, yaw)
            flight_path.append(drone_xyz)

            rgb = render_synthetic_camera_frame(
                gt_items, drone_xyz, drone_rpy, GIMBAL_TARGET_PITCH
            )
            dets = detector.detect(rgb, altitude_m=z)
            if dets:
                mapper.update(
                    detections=dets,
                    img_w=640,
                    img_h=480,
                    fov_rad=1.0,
                    drone_xyz=drone_xyz,
                    drone_rpy=drone_rpy,
                    gimbal_pitch=GIMBAL_TARGET_PITCH,
                    sim_time_s=sim_time,
                    rgb_frame=rgb,
                    frames_dir=frames_dir,
                )
            sim_time += dt

    metrics = mapper.evaluate_against_ground_truth(gt_items, match_radius_m=1.4)
    paths = mapper.export_all(
        output_dir=output_dir,
        flight_path=flight_path,
        mission_meta={
            "duration_s": round(sim_time, 1),
            "altitude_m": SURVEY_ALTITUDE_M,
            "detector_mode": "cv_verified_offline",
        },
        gt_items=gt_items,
    )

    print("World & PROTO validation: PASSED (20 ground-truth litter items parsed)")
    print(f"Offline Survey Metrics: {metrics}")
    for k, p in paths.items():
        assert os.path.isfile(p) and os.path.getsize(p) > 0, f"Missing/empty output: {p}"
        print(f"  Generated {k:4s}: {p} ({os.path.getsize(p)} bytes)")

    assert metrics["precision"] >= 0.90, f"Precision too low: {metrics}"
    assert metrics["recall"] >= 0.90, f"Recall too low: {metrics}"
    assert metrics["class_accuracy"] >= 0.90, f"Class accuracy too low: {metrics}"
    assert metrics["mean_loc_error_m"] <= 0.35, f"Localization error too high: {metrics}"
    print("ALL VERIFICATION CHECKS PASSED!")


if __name__ == "__main__":
    gt = validate_world_and_protos()
    run_offline_survey_test(gt)
