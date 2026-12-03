"""
3D Camera-to-Ground Projection, Spatial Waste Clustering, and Map/Report Generation.

Projects 2D camera detections onto the world ground plane using live drone pose
(GPS + InertialUnit roll/pitch/yaw + camera gimbal pitch + camera intrinsics),
clusters repeated observations across frames into unique waste pins, and exports:
  - output/waste_map.png
  - output/waste_report.html
  - output/detections.json
  - output/detections.csv
"""

from __future__ import annotations

import csv
import json
import math
import os
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image, ImageDraw

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

from detector import CLASS_COLORS_RGB, Detection, LITTER_CLASSES


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def classify_zone(x: float, y: float) -> str:
    """Determine which survey zone a world coordinate belongs to."""
    if y < -15.0:
        return "ocean"
    if y < -0.8:
        return "beach"
    if y <= 0.8:
        return "boardwalk"
    return "park"


def project_pixel_to_ground(
    u: float,
    v: float,
    img_w: int,
    img_h: int,
    fov_rad: float,
    drone_xyz: Tuple[float, float, float],
    drone_rpy: Tuple[float, float, float],
    gimbal_pitch: float,
    ground_z: float = 0.04,
) -> Optional[Tuple[float, float]]:
    """
    Intersect the camera pixel ray (u, v) with the horizontal plane z = ground_z.

    Conventions (Webots R2022b+ ENU / FLU):
      - Body: +X forward, +Y left, +Z up
      - Gimbal pitch > 0 tilts camera downward around +Y body axis
      - Image: +u right (-Y when looking forward), +v down (-Z when looking forward)
    """
    fx = (img_w * 0.5) / math.tan(fov_rad * 0.5)
    fy = fx
    cx = (img_w - 1) * 0.5
    cy = (img_h - 1) * 0.5

    # Ray in camera FLU frame before gimbal tilt
    d_cam = np.array([1.0, -(u - cx) / fx, -(v - cy) / fy], dtype=np.float64)
    d_cam /= np.linalg.norm(d_cam)

    # Apply gimbal tilt around body +Y axis, then drone attitude R_z(yaw) R_y(pitch) R_x(roll)
    roll, pitch, yaw = drone_rpy
    r_wb = _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)
    d_world = r_wb @ (_rot_y(gimbal_pitch) @ d_cam)

    # Reject rays pointing near/above horizon (keep steep downward looks for high accuracy)
    if d_world[2] >= -0.25:
        return None

    cam_offset_body = np.array([0.10, 0.0, -0.04], dtype=np.float64)
    cam_pos = np.array(drone_xyz, dtype=np.float64) + r_wb @ cam_offset_body

    t = (ground_z - cam_pos[2]) / d_world[2]
    if t <= 0.5 or t > 35.0:
        return None

    hit_x = float(cam_pos[0] + t * d_world[0])
    hit_y = float(cam_pos[1] + t * d_world[1])

    # Survey bounds check (ignore far edges / ocean)
    if abs(hit_x) > 26.0 or hit_y < -15.2 or hit_y > 18.0:
        return None
    return (hit_x, hit_y)


@dataclass
class WasteCluster:
    """Clustered real-world waste item aggregated over multiple video frames."""
    waste_id: int
    x: float
    y: float
    zone: str
    class_votes: Counter = field(default_factory=Counter)
    confidences: List[float] = field(default_factory=list)
    first_seen_s: float = 0.0
    last_seen_s: float = 0.0
    snapshot_relpath: Optional[str] = None

    @property
    def cls(self) -> str:
        return self.class_votes.most_common(1)[0][0]

    @property
    def observations(self) -> int:
        return len(self.confidences)

    @property
    def mean_confidence(self) -> float:
        return sum(self.confidences) / max(1, len(self.confidences))

    def add_observation(self, x: float, y: float, cls_name: str, conf: float, sim_time_s: float) -> None:
        n = self.observations
        self.x = (self.x * n + x) / (n + 1)
        self.y = (self.y * n + y) / (n + 1)
        self.zone = classify_zone(self.x, self.y)
        self.class_votes[cls_name] += 1
        self.confidences.append(conf)
        self.last_seen_s = sim_time_s


class WasteMapper:
    """Maintains geo-located waste inventory, flight path, and exports map/reports."""

    def __init__(self, cluster_radius_m: float = 1.25, min_observations: int = 2) -> None:
        self.cluster_radius_m = cluster_radius_m
        self.min_observations = min_observations
        self.clusters: List[WasteCluster] = []
        self._next_id = 1

    def update(
        self,
        detections: List[Detection],
        img_w: int,
        img_h: int,
        fov_rad: float,
        drone_xyz: Tuple[float, float, float],
        drone_rpy: Tuple[float, float, float],
        gimbal_pitch: float,
        sim_time_s: float,
        rgb_frame: Optional[np.ndarray] = None,
        frames_dir: Optional[str] = None,
    ) -> List[Tuple[Detection, Tuple[float, float]]]:
        """Project detections to world coordinates and merge into spatial clusters."""
        projected: List[Tuple[Detection, Tuple[float, float]]] = []
        new_pin_created = False

        for det in detections:
            u, v = det.center
            xy = project_pixel_to_ground(
                u, v, img_w, img_h, fov_rad, drone_xyz, drone_rpy, gimbal_pitch
            )
            if xy is None:
                continue

            wx, wy = xy
            projected.append((det, (wx, wy)))

            best_cluster: Optional[WasteCluster] = None
            best_dist = float("inf")
            for cl in self.clusters:
                dist = math.hypot(cl.x - wx, cl.y - wy)
                radius = self.cluster_radius_m if cl.cls == det.cls else self.cluster_radius_m * 0.65
                if dist <= radius and dist < best_dist:
                    best_dist = dist
                    best_cluster = cl

            if best_cluster is not None:
                best_cluster.add_observation(wx, wy, det.cls, det.confidence, sim_time_s)
            else:
                cluster = WasteCluster(
                    waste_id=self._next_id,
                    x=wx,
                    y=wy,
                    zone=classify_zone(wx, wy),
                    first_seen_s=sim_time_s,
                    last_seen_s=sim_time_s,
                )
                cluster.class_votes[det.cls] += 1
                cluster.confidences.append(det.confidence)
                self.clusters.append(cluster)
                self._next_id += 1
                new_pin_created = True

        if new_pin_created and rgb_frame is not None and frames_dir is not None:
            os.makedirs(frames_dir, exist_ok=True)
            fname = f"detection_t{sim_time_s:06.1f}.png".replace(".", "_", 1)
            # Keep clean filename with one dot
            fname = f"detection_t{int(sim_time_s * 10):05d}.png"
            fpath = os.path.join(frames_dir, fname)
            save_annotated_frame(rgb_frame, projected, fpath, sim_time_s)
            # Attach snapshot to newly created clusters
            rel = f"frames/{fname}"
            for cl in self.clusters:
                if cl.snapshot_relpath is None and abs(cl.first_seen_s - sim_time_s) < 1e-6:
                    cl.snapshot_relpath = rel

        return projected

    def confirmed_clusters(self) -> List[WasteCluster]:
        """Return clusters observed at least `min_observations` times (filters 1-frame noise)."""
        confirmed = [c for c in self.clusters if c.observations >= self.min_observations]
        # Re-number cleanly 1..N for final reporting
        return sorted(confirmed, key=lambda c: c.first_seen_s)

    def evaluate_against_ground_truth(
        self, gt_items: List[Dict], match_radius_m: float = 1.4
    ) -> Dict[str, float]:
        """Compute precision, recall, F1, class accuracy, and localization RMSE vs ground truth."""
        preds = self.confirmed_clusters()
        if not preds or not gt_items:
            return {
                "gt_count": len(gt_items),
                "pred_count": len(preds),
                "tp": 0,
                "fp": len(preds),
                "fn": len(gt_items),
                "precision": 0.0,
                "recall": 0.0,
                "f1": 0.0,
                "class_accuracy": 0.0,
                "mean_loc_error_m": 0.0,
            }

        matched_gt = set()
        tp = 0
        cls_correct = 0
        errors: List[float] = []

        for p in preds:
            best_i = -1
            best_d = float("inf")
            for i, gt in enumerate(gt_items):
                if i in matched_gt:
                    continue
                d = math.hypot(p.x - gt["x"], p.y - gt["y"])
                if d <= match_radius_m and d < best_d:
                    best_d = d
                    best_i = i
            if best_i >= 0:
                matched_gt.add(best_i)
                tp += 1
                errors.append(best_d)
                if p.cls == gt_items[best_i]["cls"]:
                    cls_correct += 1

        fp = len(preds) - tp
        fn = len(gt_items) - tp
        prec = tp / float(max(1, tp + fp))
        rec = tp / float(max(1, tp + fn))
        f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        return {
            "gt_count": len(gt_items),
            "pred_count": len(preds),
            "tp": tp,
            "fp": fp,
            "fn": fn,
            "precision": round(prec, 3),
            "recall": round(rec, 3),
            "f1": round(f1, 3),
            "class_accuracy": round(cls_correct / float(max(1, tp)), 3),
            "mean_loc_error_m": round(float(np.mean(errors)) if errors else 0.0, 3),
        }

    def export_all(
        self,
        output_dir: str,
        flight_path: List[Tuple[float, float, float]],
        mission_meta: Optional[Dict] = None,
        gt_items: Optional[List[Dict]] = None,
    ) -> Dict[str, str]:
        """Export CSV, JSON, PNG map, and interactive HTML dashboard."""
        os.makedirs(output_dir, exist_ok=True)
        confirmed = self.confirmed_clusters()

        metrics = self.evaluate_against_ground_truth(gt_items) if gt_items else None
        meta = mission_meta or {}
        if metrics:
            meta["evaluation"] = metrics

        csv_path = os.path.join(output_dir, "detections.csv")
        json_path = os.path.join(output_dir, "detections.json")
        map_path = os.path.join(output_dir, "waste_map.png")
        html_path = os.path.join(output_dir, "waste_report.html")

        self._write_csv(confirmed, csv_path)
        self._write_json(confirmed, json_path, meta)
        self._render_waste_map(confirmed, flight_path, map_path, meta)
        self._write_html_report(confirmed, flight_path, html_path, meta)

        return {
            "csv": csv_path,
            "json": json_path,
            "map": map_path,
            "html": html_path,
        }

    @staticmethod
    def _write_csv(clusters: List[WasteCluster], path: str) -> None:
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "waste_id", "class", "x_m", "y_m", "zone",
                "confidence", "observations", "first_seen_s", "last_seen_s", "snapshot"
            ])
            for idx, cl in enumerate(clusters, start=1):
                writer.writerow([
                    idx,
                    cl.cls,
                    f"{cl.x:.3f}",
                    f"{cl.y:.3f}",
                    cl.zone,
                    f"{cl.mean_confidence:.3f}",
                    cl.observations,
                    f"{cl.first_seen_s:.2f}",
                    f"{cl.last_seen_s:.2f}",
                    cl.snapshot_relpath or "",
                ])

    @staticmethod
    def _write_json(clusters: List[WasteCluster], path: str, meta: Dict) -> None:
        by_class = Counter(c.cls for c in clusters)
        by_zone = Counter(c.zone for c in clusters)
        payload = {
            "summary": {
                "total_detected_waste": len(clusters),
                "by_class": dict(by_class),
                "by_zone": dict(by_zone),
                **meta,
            },
            "detections": [
                {
                    "id": idx,
                    "class": cl.cls,
                    "x_m": round(cl.x, 3),
                    "y_m": round(cl.y, 3),
                    "zone": cl.zone,
                    "confidence": round(cl.mean_confidence, 3),
                    "observations": cl.observations,
                    "first_seen_s": round(cl.first_seen_s, 2),
                    "last_seen_s": round(cl.last_seen_s, 2),
                    "snapshot": cl.snapshot_relpath,
                }
                for idx, cl in enumerate(clusters, start=1)
            ],
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    @staticmethod
    def _render_waste_map(
        clusters: List[WasteCluster],
        flight_path: List[Tuple[float, float, float]],
        path: str,
        meta: Dict,
    ) -> None:
        fig = plt.figure(figsize=(16.5, 9.0), dpi=170)
        fig.patch.set_facecolor("#ffffff")
        gs = fig.add_gridspec(2, 2, width_ratios=[3.2, 1.3], height_ratios=[1.35, 1.0], wspace=0.40, hspace=0.22)
        ax = fig.add_subplot(gs[:, 0])
        ax_stats = fig.add_subplot(gs[0, 1])
        ax_bars = fig.add_subplot(gs[1, 1])

        # Terrain zones
        ax.add_patch(patches.Rectangle((-25, -20), 50, 5, facecolor="#2e8bc0", alpha=0.88, zorder=0))
        ax.add_patch(patches.Rectangle((-25, -15.2), 50, 0.35, facecolor="#e9f5f9", alpha=0.92, zorder=1))
        ax.add_patch(patches.Rectangle((-25, -15), 50, 14.2, facecolor="#edd8a7", alpha=0.95, zorder=0))
        ax.add_patch(patches.Rectangle((-25, -0.8), 50, 1.6, facecolor="#a67c52", alpha=0.92, zorder=1))
        ax.plot([-25, 25], [-0.82, -0.82], color="#5c3d22", lw=2.0, zorder=1)
        ax.plot([-25, 25], [0.82, 0.82], color="#5c3d22", lw=2.0, zorder=1)
        ax.add_patch(patches.Rectangle((-25, 0.8), 50, 17.2, facecolor="#78b664", alpha=0.92, zorder=0))

        # Zone labels
        ax.text(-24.0, -18.5, "OCEAN WATER", color="white", fontsize=9, fontweight="bold", alpha=0.95)
        ax.text(-24.0, -1.9, "SANDY BEACH ZONE", color="#6b5629", fontsize=9, fontweight="bold", alpha=0.88)
        ax.text(-24.0, -0.25, "BOARDWALK", color="white", fontsize=8, fontweight="bold", alpha=0.95)
        ax.text(-24.0, 16.5, "PUBLIC PARK ZONE", color="#1e4914", fontsize=9, fontweight="bold", alpha=0.88)

        # Static landmarks (helipad, drone icon, towels/umbrellas, trees, benches, bins)
        ax.add_patch(patches.Rectangle((-18.9, -12.9), 1.8, 1.8, facecolor="#2f3337", edgecolor="#f5c71a", lw=1.8, zorder=2))
        ax.scatter(-18.0, -12.0, s=240, c="#ff5e14", marker="X", edgecolors="black", linewidths=1.2, label="Survey Drone (Home)", zorder=6)
        ax.text(-18.0, -14.0, "Drone / Helipad", color="#111", fontsize=8, ha="center", fontweight="bold")

        # Beach towels & umbrellas
        ax.add_patch(patches.Rectangle((-8.95, -10.0), 1.9, 1.05, angle=14, facecolor="#e85252", alpha=0.65, edgecolor="#a82828", lw=0.8, zorder=1))
        ax.add_patch(patches.Rectangle((8.08, -9.5), 1.85, 1.0, angle=-10, facecolor="#2e94d9", alpha=0.65, edgecolor="#165a8a", lw=0.8, zorder=1))
        ax.add_patch(patches.Circle((-7.0, -9.9), 1.1, facecolor="#e63d3d", alpha=0.45, edgecolor="#8c1818", lw=1.0, zorder=2))
        ax.add_patch(patches.Circle((10.0, -9.3), 1.1, facecolor="#248ad9", alpha=0.45, edgecolor="#104e82", lw=1.0, zorder=2))

        # Palm & Park Trees
        for tx, ty in [(-20.5, -4.0), (-4.5, -3.5), (12.5, -3.8), (21.0, -5.0)]:
            ax.add_patch(patches.Circle((tx, ty), 1.35, facecolor="#3f8f3b", alpha=0.55, edgecolor="#255e22", lw=1.0, zorder=2))
        for tx, ty in [(-19.0, 8.0), (-7.5, 11.5), (4.5, 12.0), (19.5, 7.5)]:
            ax.add_patch(patches.Circle((tx, ty), 1.55, facecolor="#336b2c", alpha=0.55, edgecolor="#1c4217", lw=1.0, zorder=2))

        # Benches & Public Bins
        for bx in (-10.5, 1.5, 11.5):
            ax.add_patch(patches.Rectangle((bx - 0.8, 1.3), 1.6, 0.6, facecolor="#5c3d22", zorder=2))
        for pbx in (-8.8, 3.2, 10.0):
            ax.add_patch(patches.Circle((pbx, 1.5), 0.28, facecolor="#2b4c7e", edgecolor="#111", lw=0.6, zorder=2))

        # Waste Density Heatmap (Gaussian KDE over detected coordinates)
        if clusters:
            gx = np.linspace(-24, 24, 150)
            gy = np.linspace(-15, 17, 105)
            xx, yy = np.meshgrid(gx, gy)
            density = np.zeros_like(xx)
            sigma = 2.6
            for cl in clusters:
                density += np.exp(-((xx - cl.x) ** 2 + (yy - cl.y) ** 2) / (2.0 * sigma ** 2))
            if np.max(density) > 0:
                cf = ax.contourf(
                    xx, yy, density,
                    levels=np.linspace(0.25, max(0.8, float(np.max(density))), 7),
                    cmap="YlOrRd",
                    alpha=0.40,
                    zorder=2,
                )
                cbar = fig.colorbar(cf, ax=ax, fraction=0.028, pad=0.02)
                cbar.set_label("Waste Hotspot Density", fontsize=8.5, fontweight="bold")
                cbar.ax.tick_params(labelsize=7.5)

        # Drone Flight Trajectory
        if len(flight_path) >= 2:
            fp = np.array(flight_path)
            ax.plot(fp[:, 0], fp[:, 1], "--", color="#1d3557", linewidth=1.4, alpha=0.75, label="Drone Survey Path", zorder=3)
            step = max(2, len(fp) // 14)
            for i in range(1, len(fp) - 2, step):
                dx = fp[i + 1, 0] - fp[i, 0]
                dy = fp[i + 1, 1] - fp[i, 1]
                if math.hypot(dx, dy) > 0.1:
                    ax.annotate(
                        "", xy=(fp[i + 1, 0], fp[i + 1, 1]), xytext=(fp[i, 0], fp[i, 1]),
                        arrowprops=dict(arrowstyle="->", color="#1d3557", lw=1.4, alpha=0.85, mutation_scale=12),
                        zorder=3,
                    )

        # Detected Waste Pins
        markers = {
            "plastic_bottle": "o",
            "aluminum_can": "^",
            "plastic_bag": "s",
            "cardboard_box": "D",
            "coffee_cup": "P",
        }
        plotted_classes = set()
        for idx, cl in enumerate(clusters, start=1):
            rgb = tuple(c / 255.0 for c in CLASS_COLORS_RGB.get(cl.cls, (220, 40, 40)))
            lbl = cl.cls.replace("_", " ").title() if cl.cls not in plotted_classes else None
            plotted_classes.add(cl.cls)
            ax.scatter(
                cl.x, cl.y,
                s=115,
                c=[rgb],
                marker=markers.get(cl.cls, "o"),
                edgecolors="black",
                linewidths=1.1,
                label=lbl,
                zorder=5,
            )
            ax.text(
                cl.x + 0.45, cl.y + 0.35, f"#{idx}",
                fontsize=7.5, fontweight="bold", color="#111111",
                bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.78),
                zorder=6,
            )

        ax.set_xlim(-25, 25)
        ax.set_ylim(-19.5, 18)
        ax.set_aspect("equal")
        ax.set_xlabel("East-West X (meters)", fontsize=10, fontweight="bold")
        ax.set_ylabel("South-North Y (meters)", fontsize=10, fontweight="bold")
        ax.set_title("Aerial Drone Litter Survey — Geo-Located Waste Map", fontsize=13, fontweight="bold", pad=10)
        ax.grid(True, linestyle=":", alpha=0.35, color="#333333")
        ax.legend(loc="lower right", fontsize=8, framealpha=0.92, ncol=2)

        # Right-side Breakdown Panel
        ax_stats.axis("off")
        by_class = Counter(c.cls for c in clusters)
        by_zone = Counter(c.zone for c in clusters)

        lines = [
            "SURVEY SUMMARY",
            "-" * 24,
            f"Total Waste Items : {len(clusters)}",
            f"Beach Zone        : {by_zone.get('beach', 0)}",
            f"Park Zone         : {by_zone.get('park', 0)}",
            f"Boardwalk         : {by_zone.get('boardwalk', 0)}",
            "",
            "BY CATEGORY",
            "-" * 24,
        ]
        for cls_name in LITTER_CLASSES:
            lines.append(f"{cls_name.replace('_', ' ').title():16s}: {by_class.get(cls_name, 0)}")

        if "duration_s" in meta:
            lines.extend(["", "FLIGHT TELEMETRY", "-" * 24, f"Survey Duration : {meta['duration_s']:.1f} s"])
        if "altitude_m" in meta:
            lines.append(f"Cruise Altitude : {meta['altitude_m']:.1f} m")
        if "evaluation" in meta:
            ev = meta["evaluation"]
            lines.extend([
                "",
                "DETECTION ACCURACY",
                "-" * 24,
                f"Precision       : {ev['precision']*100:.1f}%",
                f"Recall          : {ev['recall']*100:.1f}%",
                f"F1 Score        : {ev['f1']*100:.1f}%",
                f"Mean Loc Error  : {ev['mean_loc_error_m']:.2f} m",
            ])

        ax_stats.text(
            0.02, 0.98, "\n".join(lines),
            va="top", ha="left", family="monospace", fontsize=8.8,
            bbox=dict(boxstyle="round,pad=0.55", fc="#f6f8fa", ec="#d0d7de"),
            transform=ax_stats.transAxes,
        )

        # Bottom-right Category Breakdown Bar Chart
        cats = [c.replace("_", " ").title() for c in LITTER_CLASSES]
        counts = [by_class.get(c, 0) for c in LITTER_CLASSES]
        bar_cols = [tuple(v / 255.0 for v in CLASS_COLORS_RGB[c]) for c in LITTER_CLASSES]
        y_pos = np.arange(len(cats))
        bars = ax_bars.barh(y_pos, counts, color=bar_cols, edgecolor="#1e293b", linewidth=0.8)
        ax_bars.set_yticks(y_pos)
        ax_bars.set_yticklabels(cats, fontsize=8.5, fontweight="bold")
        ax_bars.invert_yaxis()
        ax_bars.set_xlabel("Detected Count", fontsize=8.5, fontweight="bold")
        ax_bars.set_title("Waste Breakdown by Type", fontsize=10, fontweight="bold", pad=6)
        ax_bars.set_xlim(0, max(6, max(counts) + 1.5))
        ax_bars.grid(axis="x", linestyle=":", alpha=0.4)
        for bar, cnt in zip(bars, counts):
            ax_bars.text(cnt + 0.15, bar.get_y() + bar.get_height() / 2, str(cnt), va="center", fontsize=8.5, fontweight="bold")

        fig.savefig(path, bbox_inches="tight", dpi=170)
        plt.close(fig)

    @staticmethod
    def _write_html_report(
        clusters: List[WasteCluster],
        flight_path: List[Tuple[float, float, float]],
        path: str,
        meta: Dict,
    ) -> None:
        by_class = Counter(c.cls for c in clusters)
        by_zone = Counter(c.zone for c in clusters)

        rows_html = []
        points_js = []
        for idx, cl in enumerate(clusters, start=1):
            rgb = CLASS_COLORS_RGB.get(cl.cls, (200, 40, 40))
            hex_col = f"#{rgb[0]:02x}{rgb[1]:02x}{rgb[2]:02x}"
            snap_html = (
                f'<a href="{cl.snapshot_relpath}" target="_blank">View Frame</a>'
                if cl.snapshot_relpath else "—"
            )
            rows_html.append(
                f"<tr data-cls='{cl.cls}' data-zone='{cl.zone}'>"
                f"<td>#{idx}</td>"
                f"<td><span class='badge' style='background:{hex_col}'>{cl.cls.replace('_', ' ').title()}</span></td>"
                f"<td>{cl.x:.2f} m</td><td>{cl.y:.2f} m</td>"
                f"<td>{cl.zone.title()}</td>"
                f"<td>{cl.mean_confidence*100:.0f}%</td>"
                f"<td>{cl.observations}</td>"
                f"<td>{cl.first_seen_s:.1f} s</td>"
                f"<td>{snap_html}</td></tr>"
            )
            points_js.append({
                "id": idx,
                "cls": cl.cls,
                "label": cl.cls.replace("_", " ").title(),
                "x": round(cl.x, 3),
                "y": round(cl.y, 3),
                "zone": cl.zone,
                "conf": round(cl.mean_confidence, 3),
                "color": hex_col,
            })

        fp_js = [[round(p[0], 2), round(p[1], 2)] for p in flight_path[::max(1, len(flight_path) // 250)]]
        ev = meta.get("evaluation")
        eval_card = (
            f"<div class='card'><div class='k'>F1 / Loc Error</div>"
            f"<div class='v'>{ev['f1']*100:.0f}% / {ev['mean_loc_error_m']:.2f}m</div></div>"
            if ev else ""
        )

        html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>Drone Litter Survey — Waste Location Report</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; margin: 0; background: #0f172a; color: #e2e8f0; }}
  header {{ padding: 20px 32px; background: linear-gradient(135deg, #0ea5e9, #10b981); color: #082f49; }}
  header h1 {{ margin: 0; font-size: 24px; }}
  header p {{ margin: 4px 0 0; opacity: 0.9; font-weight: 500; }}
  .wrap {{ max-width: 1240px; margin: 24px auto; padding: 0 24px 48px; }}
  .cards {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 14px; margin-bottom: 22px; }}
  .card {{ background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 14px 16px; }}
  .card .k {{ font-size: 12px; text-transform: uppercase; color: #94a3b8; letter-spacing: 0.05em; }}
  .card .v {{ font-size: 24px; font-weight: 700; margin-top: 6px; color: #f8fafc; }}
  .panel {{ background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 18px; margin-bottom: 22px; }}
  .toolbar {{ display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 12px; align-items: center; }}
  .btn {{ background: #334155; color: #f1f5f9; border: none; padding: 7px 12px; border-radius: 6px; cursor: pointer; font-size: 13px; }}
  .btn.active {{ background: #0ea5e9; color: #082f49; font-weight: 600; }}
  canvas {{ width: 100%; height: auto; border-radius: 8px; background: #0b1324; display: block; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.5px; }}
  th, td {{ padding: 9px 10px; border-bottom: 1px solid #334155; text-align: left; }}
  th {{ color: #94a3b8; font-weight: 600; }}
  .badge {{ display: inline-block; padding: 3px 9px; border-radius: 999px; color: white; font-size: 12px; font-weight: 600; }}
  a {{ color: #38bdf8; }}
</style>
</head>
<body>
<header>
  <h1>Autonomous Drone Litter Survey &amp; Waste Map</h1>
  <p>Public Beach &amp; Park Aerial Inspection Report &bull; DJI Mavic 2 Pro (Webots)</p>
</header>
<div class="wrap">
  <div class="cards">
    <div class="card"><div class="k">Total Waste Detected</div><div class="v">{len(clusters)}</div></div>
    <div class="card"><div class="k">Beach Zone</div><div class="v">{by_zone.get('beach', 0)}</div></div>
    <div class="card"><div class="k">Park Zone</div><div class="v">{by_zone.get('park', 0)}</div></div>
    <div class="card"><div class="k">Most Common</div><div class="v" style="font-size:18px">{(by_class.most_common(1)[0][0].replace('_',' ').title() if by_class else 'None')}</div></div>
    {eval_card}
  </div>

  <div class="panel">
    <div class="toolbar">
      <strong>Filter Category:</strong>
      <button class="btn active" onclick="setFilter('all', this)">All ({len(clusters)})</button>
      <button class="btn" onclick="setFilter('plastic_bottle', this)">Plastic Bottles ({by_class.get('plastic_bottle', 0)})</button>
      <button class="btn" onclick="setFilter('aluminum_can', this)">Aluminum Cans ({by_class.get('aluminum_can', 0)})</button>
      <button class="btn" onclick="setFilter('plastic_bag', this)">Plastic Bags ({by_class.get('plastic_bag', 0)})</button>
      <button class="btn" onclick="setFilter('cardboard_box', this)">Cardboard Boxes ({by_class.get('cardboard_box', 0)})</button>
      <button class="btn" onclick="setFilter('coffee_cup', this)">Coffee Cups ({by_class.get('coffee_cup', 0)})</button>
    </div>
    <canvas id="mapCanvas" width="1100" height="680"></canvas>
    <p id="hoverInfo" style="margin:8px 0 0; font-size:13px; color:#94a3b8;">Hover over any waste marker to inspect GPS/world coordinates.</p>
  </div>

  <div class="panel">
    <h3 style="margin-top:0">Geo-Located Waste Inventory</h3>
    <table>
      <thead>
        <tr><th>ID</th><th>Category</th><th>X (East)</th><th>Y (North)</th><th>Zone</th><th>Confidence</th><th>Obs</th><th>First Seen</th><th>Snapshot</th></tr>
      </thead>
      <tbody id="wasteTable">
        {''.join(rows_html)}
      </tbody>
    </table>
  </div>
</div>

<script>
const POINTS = {json.dumps(points_js)};
const FLIGHT = {json.dumps(fp_js)};
let activeFilter = 'all';

const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
const W = canvas.width, H = canvas.height;

function worldToPx(x, y) {{
  const px = ((x + 25) / 50) * W;
  const py = ((18 - y) / 37.5) * H;
  return [px, py];
}}

function drawMap() {{
  ctx.clearRect(0, 0, W, H);
  // Park Grass
  let [x0, y0] = worldToPx(-25, 18), [x1, y1] = worldToPx(25, 0.8);
  ctx.fillStyle = '#68a357'; ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  // Boardwalk
  [x0, y0] = worldToPx(-25, 0.8); [x1, y1] = worldToPx(25, -0.8);
  ctx.fillStyle = '#9c7853'; ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  // Beach Sand
  [x0, y0] = worldToPx(-25, -0.8); [x1, y1] = worldToPx(25, -15);
  ctx.fillStyle = '#e5cf99'; ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  // Ocean
  [x0, y0] = worldToPx(-25, -15); [x1, y1] = worldToPx(25, -19.5);
  ctx.fillStyle = '#2c82b5'; ctx.fillRect(x0, y0, x1 - x0, y1 - y0);

  // Boardwalk curbs
  ctx.fillStyle = '#5c3d22';
  [x0, y0] = worldToPx(-25, 0.85); [x1, y1] = worldToPx(25, 0.78); ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  [x0, y0] = worldToPx(-25, -0.78); [x1, y1] = worldToPx(25, -0.85); ctx.fillRect(x0, y0, x1 - x0, y1 - y0);

  // Trees & Umbrellas
  [[-20.5, -4], [-4.5, -3.5], [12.5, -3.8], [21, -5]].forEach(([tx, ty]) => {{
    const [px, py] = worldToPx(tx, ty);
    ctx.fillStyle = 'rgba(63, 143, 59, 0.55)'; ctx.beginPath(); ctx.arc(px, py, 18, 0, Math.PI * 2); ctx.fill();
  }});
  [[-19, 8], [-7.5, 11.5], [4.5, 12], [19.5, 7.5]].forEach(([tx, ty]) => {{
    const [px, py] = worldToPx(tx, ty);
    ctx.fillStyle = 'rgba(42, 95, 36, 0.55)'; ctx.beginPath(); ctx.arc(px, py, 20, 0, Math.PI * 2); ctx.fill();
  }});
  [[-7, -9.9, '#e63d3d'], [10, -9.3, '#248ad9']].forEach(([ux, uy, uc]) => {{
    const [px, py] = worldToPx(ux, uy);
    ctx.fillStyle = uc; ctx.globalAlpha = 0.55; ctx.beginPath(); ctx.arc(px, py, 15, 0, Math.PI * 2); ctx.fill(); ctx.globalAlpha = 1.0;
  }});

  // Helipad & Drone Home Icon
  [x0, y0] = worldToPx(-18.9, -11.1); [x1, y1] = worldToPx(-17.1, -12.9);
  ctx.fillStyle = '#2f3337'; ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  ctx.strokeStyle = '#f5c71a'; ctx.lineWidth = 2; ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
  const [dxh, dyh] = worldToPx(-18, -12);
  ctx.fillStyle = '#ff5e14'; ctx.beginPath(); ctx.arc(dxh, dyh, 7, 0, Math.PI * 2); ctx.fill();

  // Grid
  ctx.strokeStyle = 'rgba(0,0,0,0.12)';
  ctx.lineWidth = 1;
  for (let x = -20; x <= 20; x += 5) {{
    const [gx, gy0] = worldToPx(x, 18); const [, gy1] = worldToPx(x, -19.5);
    ctx.beginPath(); ctx.moveTo(gx, gy0); ctx.lineTo(gx, gy1); ctx.stroke();
  }}
  for (let y = -15; y <= 15; y += 5) {{
    const [gx0, gy] = worldToPx(-25, y); const [gx1] = worldToPx(25, y);
    ctx.beginPath(); ctx.moveTo(gx0, gy); ctx.lineTo(gx1, gy); ctx.stroke();
  }}

  // Flight Path
  if (FLIGHT.length > 1) {{
    ctx.strokeStyle = 'rgba(29, 53, 87, 0.7)';
    ctx.setLineDash([6, 5]);
    ctx.lineWidth = 2;
    ctx.beginPath();
    FLIGHT.forEach((pt, idx) => {{
      const [px, py] = worldToPx(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }});
    ctx.stroke();
    ctx.setLineDash([]);
  }}

  // Waste Pins
  POINTS.forEach(p => {{
    if (activeFilter !== 'all' && p.cls !== activeFilter) return;
    const [px, py] = worldToPx(p.x, p.y);
    ctx.fillStyle = p.color;
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(px, py, 9, 0, Math.PI * 2);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 11px sans-serif';
    ctx.fillText('#' + p.id, px + 11, py + 4);
  }});
}}

function setFilter(cls, btn) {{
  activeFilter = cls;
  document.querySelectorAll('.btn').forEach(b => b.classList.remove('active'));
  btn.classList.add('active');
  document.querySelectorAll('#wasteTable tr').forEach(tr => {{
    tr.style.display = (cls === 'all' || tr.dataset.cls === cls) ? '' : 'none';
  }});
  drawMap();
}}

canvas.addEventListener('mousemove', e => {{
  const rect = canvas.getBoundingClientRect();
  const mx = (e.clientX - rect.left) * (W / rect.width);
  const my = (e.clientY - rect.top) * (H / rect.height);
  let hit = null;
  POINTS.forEach(p => {{
    if (activeFilter !== 'all' && p.cls !== activeFilter) return;
    const [px, py] = worldToPx(p.x, p.y);
    if (Math.hypot(mx - px, my - py) < 14) hit = p;
  }});
  const info = document.getElementById('hoverInfo');
  info.textContent = hit
    ? `Waste #${{hit.id}} — ${{hit.label}} | Position: (${{hit.x}} m, ${{hit.y}} m) | Zone: ${{hit.zone}} | Confidence: ${{(hit.conf*100).toFixed(0)}}%`
    : 'Hover over any waste marker to inspect GPS/world coordinates.';
}});

drawMap();
</script>
</body>
</html>
"""
        with open(path, "w", encoding="utf-8") as f:
            f.write(html)


def save_annotated_frame(
    rgb: np.ndarray,
    projected_detections: List[Tuple[Detection, Tuple[float, float]]],
    out_path: str,
    sim_time_s: float,
) -> None:
    """Save an RGB camera frame annotated with bounding boxes, classes, and world coordinates."""
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    for det, (wx, wy) in projected_detections:
        col = CLASS_COLORS_RGB.get(det.cls, (255, 60, 60))
        draw.rectangle([det.x1, det.y1, det.x2, det.y2], outline=col, width=2)
        tag = f"{det.cls} {det.confidence:.2f} ({wx:.1f},{wy:.1f})"
        tx = max(2, det.x1)
        ty = max(2, det.y1 - 14)
        draw.rectangle([tx - 1, ty - 1, tx + len(tag) * 6 + 4, ty + 11], fill=(15, 23, 42))
        draw.text((tx + 2, ty), tag, fill=(248, 250, 252))
    draw.text((8, 8), f"Survey t={sim_time_s:.1f}s | Detections={len(projected_detections)}", fill=(255, 255, 255))
    img.save(out_path)
