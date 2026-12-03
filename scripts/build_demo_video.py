"""
Build a polished <2 minute (approx. 75s) HD Demo Video (1280x720 @ 15 fps)
from the live Webots camera stream, telemetry, and final Waste Map.
Uses Webots' bundled ffmpeg.exe (or PATH ffmpeg).
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
from typing import Dict, List

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CTRL_DIR = os.path.join(ROOT, "controllers", "drone_litter_survey")
sys.path.insert(0, CTRL_DIR)

from detector import CLASS_COLORS_RGB  # noqa: E402

OUT_DIR = os.path.join(ROOT, "output")
VIDEO_STREAM_DIR = os.path.join(OUT_DIR, "video_stream")
COMPOSED_DIR = os.path.join(OUT_DIR, "_demo_frames")


def find_ffmpeg() -> str:
    try:
        import imageio_ffmpeg  # type: ignore
        exe = imageio_ffmpeg.get_ffmpeg_exe()
        if exe and os.path.isfile(exe):
            return exe
    except Exception:
        pass
    found = shutil.which("ffmpeg")
    if found:
        return found
    raise FileNotFoundError("ffmpeg executable not found. Install imageio-ffmpeg or ffmpeg.")


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ]
    for path in candidates:
        if os.path.isfile(path):
            return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


def world_to_panel(wx: float, wy: float, box: tuple[int, int, int, int]) -> tuple[int, int]:
    x0, y0, x1, y1 = box
    px = int(x0 + ((wx + 25.0) / 50.0) * (x1 - x0))
    py = int(y0 + ((18.0 - wy) / 37.5) * (y1 - y0))
    return px, py


def draw_live_map_panel(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    trail: List[tuple[float, float]],
    drone_xy: tuple[float, float],
    drone_yaw: float,
    confirmed: List[Dict],
) -> None:
    x0, y0, x1, y1 = box
    # Terrain backgrounds
    _, py_park = world_to_panel(0, 18, box)
    _, py_bw_top = world_to_panel(0, 0.8, box)
    _, py_bw_bot = world_to_panel(0, -0.8, box)
    _, py_ocean = world_to_panel(0, -15.0, box)

    draw.rectangle([x0, y0, x1, py_bw_top], fill=(120, 182, 100))
    draw.rectangle([x0, py_bw_top, x1, py_bw_bot], fill=(166, 124, 82))
    draw.rectangle([x0, py_bw_bot, x1, py_ocean], fill=(237, 216, 167))
    draw.rectangle([x0, py_ocean, x1, y1], fill=(46, 139, 192))

    # Grid lines
    for gx in range(-20, 21, 5):
        px, _ = world_to_panel(gx, 0, box)
        draw.line([(px, y0), (px, y1)], fill=(60, 60, 60, 40), width=1)
    for gy in range(-15, 16, 5):
        _, py = world_to_panel(0, gy, box)
        draw.line([(x0, py), (x1, py)], fill=(60, 60, 60, 40), width=1)

    # Helipad
    hx0, hy0 = world_to_panel(-18.9, -11.1, box)
    hx1, hy1 = world_to_panel(-17.1, -12.9, box)
    draw.rectangle([hx0, hy0, hx1, hy1], fill=(45, 50, 55), outline=(245, 199, 26), width=2)

    # Flight trail
    if len(trail) >= 2:
        pts = [world_to_panel(tx, ty, box) for tx, ty in trail]
        draw.line(pts, fill=(29, 53, 87), width=2)

    # Confirmed waste pins
    for item in confirmed:
        px, py = world_to_panel(item["x"], item["y"], box)
        col = CLASS_COLORS_RGB.get(item["cls"], (220, 40, 40))
        draw.ellipse([px - 6, py - 6, px + 6, py + 6], fill=col, outline=(15, 23, 42), width=2)

    # Enlarged Drone Marker
    dx, dy = world_to_panel(drone_xy[0], drone_xy[1], box)
    arm = 11
    for a in (0.785, 2.356, 3.927, 5.498):
        ax = int(dx + arm * math.cos(drone_yaw + a))
        ay = int(dy - arm * math.sin(drone_yaw + a))
        draw.line([(dx, dy), (ax, ay)], fill=(15, 23, 42), width=3)
        draw.ellipse([ax - 4, ay - 4, ax + 4, ay + 4], fill=(255, 196, 12), outline=(15, 23, 42), width=1)
    draw.ellipse([dx - 5, dy - 5, dx + 5, dy + 5], fill=(245, 92, 10), outline=(15, 23, 42), width=2)
    draw.rectangle([x0, y0, x1, y1], outline=(51, 65, 85), width=2)


def build_demo_video() -> str:
    ffmpeg = find_ffmpeg()
    tpath = os.path.join(VIDEO_STREAM_DIR, "telemetry.jsonl")
    if not os.path.isfile(tpath):
        raise FileNotFoundError(f"Missing Webots telemetry stream at {tpath}")

    with open(tpath, "r", encoding="utf-8") as f:
        records = [json.loads(line) for line in f if line.strip()]

    jpath = os.path.join(OUT_DIR, "detections.json")
    summary = {}
    if os.path.isfile(jpath):
        with open(jpath, "r", encoding="utf-8") as f:
            summary = json.load(f).get("summary", {})

    if os.path.isdir(COMPOSED_DIR):
        shutil.rmtree(COMPOSED_DIR)
    os.makedirs(COMPOSED_DIR, exist_ok=True)

    f_title = load_font(34, bold=True)
    f_h2 = load_font(22, bold=True)
    f_body = load_font(17, bold=False)
    f_small = load_font(14, bold=False)

    frame_counter = 0

    def save_frame(img: Image.Image, repeat: int = 1) -> None:
        nonlocal frame_counter
        for _ in range(repeat):
            frame_counter += 1
            img.save(os.path.join(COMPOSED_DIR, f"f_{frame_counter:05d}.png"))

    # 1. Intro Card (4.5 seconds @ 12 fps = 54 frames)
    intro = Image.new("RGB", (1280, 720), (15, 23, 42))
    d = ImageDraw.Draw(intro)
    d.rectangle([0, 0, 1280, 110], fill=(14, 165, 233))
    d.text((48, 24), "Autonomous Drone Litter Survey & Waste Mapping", fill=(8, 47, 73), font=f_title)
    d.text((48, 70), "Webots R2025a Simulation  |  DJI Mavic 2 Pro  |  Computer Vision + 3D Geo-Localization", fill=(8, 47, 73), font=f_body)

    d.text((54, 150), "Team Members", fill=(56, 189, 248), font=f_h2)
    d.text((64, 192), "• Member 1: Markanda Meher  (Roll No. 206126020)", fill=(241, 245, 249), font=f_body)
    d.text((64, 224), "• Member 2: Nikhil                   (Roll No. 206126021)", fill=(241, 245, 249), font=f_body)
    d.text((64, 256), "• Member 3: Vivek Kumar         (Roll No. 306426001)", fill=(241, 245, 249), font=f_body)

    d.text((54, 325), "System Pipeline", fill=(52, 211, 153), font=f_h2)
    steps = [
        "1. Boustrophedon Coverage Path Planning (7.5 m altitude, 5 passes, 27% swath overlap)",
        "2. Turn-then-Fly Outer Loop + PD Attitude & Cubic Altitude PID Flight Control",
        "3. HSV Color Segmentation + Morphological Filtering + Altitude-Scaled NMS Detection",
        "4. Pinhole Ray-to-Ground 3D Projection + Spatial Clustering + KDE Waste Density Map",
    ]
    for i, s in enumerate(steps):
        d.text((64, 368 + i * 34), s, fill=(203, 213, 225), font=f_body)

    d.text((54, 570), "Starting live Webots R2025a aerial survey demo...", fill=(250, 204, 21), font=f_h2)
    save_frame(intro, repeat=54)

    # 2. Live Split-Screen Survey (subsample so video stays ~60 seconds @ 12 fps -> ~720 frames max)
    # Records are ~0.5s apart; 500 records -> keep ~260 evenly spaced frames, 2-3 repeats each (~55s)
    stride = max(1, len(records) // 260)
    sampled = records[::stride]
    if records[-1] != sampled[-1]:
        sampled.append(records[-1])

    trail: List[tuple[float, float]] = []
    for rec in sampled:
        cam_file = os.path.join(VIDEO_STREAM_DIR, f"cam_{rec['idx']:04d}.png")
        if not os.path.isfile(cam_file):
            continue
        trail.append((rec["x"], rec["y"]))

        canvas = Image.new("RGB", (1280, 720), (15, 23, 42))
        cd = ImageDraw.Draw(canvas)

        # Header bar
        cd.rectangle([0, 0, 1280, 56], fill=(30, 41, 59))
        cd.text((24, 14), "LIVE WEBOTS AERIAL SURVEY  |  Onboard CV Camera & Real-Time Waste Map", fill=(248, 250, 252), font=f_h2)
        cd.text((990, 18), f"Sim t = {rec['t']:5.1f} s  |  Alt = {rec['z']:.1f} m", fill=(56, 189, 248), font=f_body)

        # Left: Camera Feed (640x480 scaled neatly to 620x465)
        cam_img = Image.open(cam_file).convert("RGB").resize((620, 465), Image.Resampling.BILINEAR)
        canvas.paste(cam_img, (20, 82))
        cd.rectangle([20, 82, 640, 547], outline=(56, 189, 248), width=2)
        cd.text((24, 558), f"Drone Pose: ({rec['x']:6.2f} m, {rec['y']:6.2f} m)  |  State: {rec['state']}", fill=(226, 232, 240), font=f_body)
        cd.text((24, 588), "Detector: HSV + Morphology + NMS (640x480 @ 15.6 Hz, Nadir Gimbal)", fill=(148, 163, 184), font=f_small)

        # Right: Live Map Panel
        map_box = (665, 82, 1255, 522)
        draw_live_map_panel(cd, map_box, trail, (rec["x"], rec["y"]), rec["yaw"], rec["confirmed"])
        cd.text((665, 535), f"Confirmed Geo-Located Waste Pins: {len(rec['confirmed'])}", fill=(52, 211, 153), font=f_h2)

        # Class Legend at bottom right
        lx = 665
        for cls_name, rgb in CLASS_COLORS_RGB.items():
            cd.ellipse([lx, 580, lx + 12, 592], fill=rgb, outline=(255, 255, 255))
            cd.text((lx + 16, 577), cls_name.replace("_", " ").title(), fill=(203, 213, 225), font=f_small)
            lx += 118

        cd.rectangle([20, 635, 1255, 695], fill=(30, 41, 59), outline=(51, 65, 85))
        cd.text((38, 653), "Autonomous Boustrophedon Grid Survey  •  5 Litter Categories Tracked  •  Real-Time Spatial Clustering", fill=(203, 213, 225), font=f_body)
        save_frame(canvas, repeat=2)

    # 3. Final Waste Map & Accuracy Outro (9 seconds @ 12 fps = 108 frames)
    outro = Image.new("RGB", (1280, 720), (15, 23, 42))
    od = ImageDraw.Draw(outro)
    od.rectangle([0, 0, 1280, 64], fill=(16, 185, 129))
    od.text((32, 16), "SURVEY COMPLETE — Final Geo-Located Waste Map & Evaluation", fill=(8, 47, 73), font=f_h2)

    map_path = os.path.join(OUT_DIR, "waste_map.png")
    if os.path.isfile(map_path):
        mimg = Image.open(map_path).convert("RGB")
        mimg.thumbnail((1220, 560), Image.Resampling.LANCZOS)
        mx = (1280 - mimg.width) // 2
        outro.paste(mimg, (mx, 78))

    ev = summary.get("evaluation", {})
    footer = (
        f"Detected Waste: {summary.get('total_detected_waste', 0)} items  |  "
        f"Precision: {ev.get('precision', 0)*100:.1f}%  |  Recall: {ev.get('recall', 0)*100:.1f}%  |  "
        f"F1: {ev.get('f1', 0)*100:.1f}%  |  Mean Error: {ev.get('mean_loc_error_m', 0):.3f} m"
    )
    od.text((48, 662), footer, fill=(248, 250, 252), font=f_h2)
    save_frame(outro, repeat=108)

    out_mp4 = os.path.join(OUT_DIR, "demo_video.mp4")
    cmd = [
        ffmpeg, "-y",
        "-framerate", "12",
        "-i", os.path.join(COMPOSED_DIR, "f_%05d.png"),
        "-c:v", "libx264",
        "-pix_fmt", "yuv420p",
        "-movflags", "+faststart",
        out_mp4,
    ]
    subprocess.run(cmd, check=True)
    shutil.rmtree(COMPOSED_DIR, ignore_errors=True)
    duration_s = frame_counter / 12.0
    print(f"Generated demo video: {out_mp4} ({duration_s:.1f} s, {os.path.getsize(out_mp4)} bytes)")
    return out_mp4


if __name__ == "__main__":
    build_demo_video()
