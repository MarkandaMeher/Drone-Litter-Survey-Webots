"""
Webots Python Controller: Autonomous Drone Litter Survey & Waste Mapping

Controls a DJI Mavic 2 Pro quadcopter over a public beach and park world:
  1. Takes off vertically from the launchpad to survey altitude (7.5 m).
  2. Executes an autonomous boustrophedon (lawnmower) aerial survey grid.
  3. Runs computer-vision object detection on downward-looking RGB camera frames.
  4. Projects 2D detections onto the 3D ground plane using live pose + gimbal telemetry.
  5. Clusters repeated detections into unique geo-located waste pins.
  6. Returns to home helipad, lands cleanly, and exports waste map & HTML report.

Environment variables (optional):
  LITTER_DETECTOR_MODE : 'cv' | 'hybrid' (default) | 'recognition' | 'yolo'
  YOLO_WEIGHTS         : Path to YOLOv8 .pt model if LITTER_DETECTOR_MODE='yolo'
"""

import math
import os
import sys
from typing import List, Optional, Tuple

try:
    from controller import Robot, Supervisor, Keyboard
except ImportError:
    Robot = None  # type: ignore
    Supervisor = None  # type: ignore
    Keyboard = None  # type: ignore

# Ensure local controller directory is importable regardless of Webots working dir
CONTROLLER_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(CONTROLLER_DIR, "..", ".."))
if CONTROLLER_DIR not in sys.path:
    sys.path.insert(0, CONTROLLER_DIR)

from detector import LitterDetector, raw_bgra_to_rgb  # noqa: E402
from mapper import WasteMapper, save_annotated_frame  # noqa: E402


# Empirically tuned DJI Mavic 2 Pro stabilization gains (Webots R2022b+ ENU/FLU)
K_VERTICAL_THRUST = 68.5
K_VERTICAL_OFFSET = 0.6
K_VERTICAL_P = 3.0
K_ROLL_P = 50.0
K_PITCH_P = 30.0
K_YAW_P = 2.0

SURVEY_ALTITUDE_M = 7.5
GIMBAL_TARGET_PITCH = 1.48  # ~85 deg downward (nadir survey view)
DETECTION_INTERVAL_STEPS = 8  # Run camera + CV every 64 ms (~15.6 Hz) at 8 ms basicTimeStep

# Boustrophedon (lawnmower) aerial survey grid covering Beach + Boardwalk + Park
SURVEY_WAYPOINTS: List[Tuple[float, float]] = [
    (-16.5, -11.5),
    (16.5, -11.5),
    (16.5, -5.5),
    (-16.5, -5.5),
    (-16.5, 0.5),
    (16.5, 0.5),
    (16.5, 6.5),
    (-16.5, 6.5),
    (-16.5, 12.5),
    (16.5, 12.5),
    (-18.0, -12.0),  # Return to home helipad
]


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class DroneLitterSurveyController:
    """Autonomous Mavic 2 Pro controller for aerial litter detection and mapping."""

    def __init__(self) -> None:
        if Robot is None:
            raise RuntimeError("Webots 'controller' module not found. Run this script inside Webots.")
        self.record_video = os.environ.get("RECORD_DEMO_VIDEO", "0") == "1"
        if self.record_video and Supervisor is not None:
            self.robot = Supervisor()
        else:
            self.robot = Robot()
        self.time_step = int(self.robot.getBasicTimeStep())

        # Sensors
        self.imu = self.robot.getDevice("inertial unit")
        self.imu.enable(self.time_step)
        self.gps = self.robot.getDevice("gps")
        self.gps.enable(self.time_step)
        self.gyro = self.robot.getDevice("gyro")
        self.gyro.enable(self.time_step)

        self.camera = self.robot.getDevice("camera")
        self.camera_period = self.time_step * DETECTION_INTERVAL_STEPS
        self.camera.enable(self.camera_period)
        self.cam_w = self.camera.getWidth()
        self.cam_h = self.camera.getHeight()
        self.cam_fov = self.camera.getFov()

        self.detector_mode = os.environ.get("LITTER_DETECTOR_MODE", "hybrid").lower()
        if self.detector_mode in ("hybrid", "recognition"):
            self.camera.recognitionEnable(self.camera_period)

        # Gimbal actuators & sensors
        self.cam_pitch_motor = self.robot.getDevice("camera pitch")
        self.cam_roll_motor = self.robot.getDevice("camera roll")
        self.cam_yaw_motor = self.robot.getDevice("camera yaw")
        self.cam_pitch_sensor = self.robot.getDevice("camera pitch sensor")
        self.cam_pitch_sensor.enable(self.time_step)

        # Propellers (Webots Mavic2Pro ENU ordering)
        self.propellers = [
            self.robot.getDevice("front right propeller"),
            self.robot.getDevice("front left propeller"),
            self.robot.getDevice("rear right propeller"),
            self.robot.getDevice("rear left propeller"),
        ]
        for prop in self.propellers:
            prop.setPosition(float("inf"))
            prop.setVelocity(0.0)

        # Optional keyboard pause/abort
        self.keyboard = Keyboard()
        self.keyboard.enable(self.time_step)

        # Vision & Mapping pipeline
        yolo_weights = os.environ.get("YOLO_WEIGHTS")
        self.detector = LitterDetector(
            mode=self.detector_mode,
            yolo_weights=yolo_weights,
            altitude_m=SURVEY_ALTITUDE_M,
        )
        self.mapper = WasteMapper(cluster_radius_m=1.25, min_observations=3)
        self.gt_mapper = WasteMapper(cluster_radius_m=1.0, min_observations=1)

        self.output_dir = os.path.join(PROJECT_ROOT, "output")
        self.frames_dir = os.path.join(self.output_dir, "frames")
        self.video_dir = os.path.join(self.output_dir, "video_stream")
        self.flight_path: List[Tuple[float, float, float]] = []
        self._last_video_sample_s = -1.0
        self._video_idx = 0

        # Flight state machine: TAKEOFF -> SURVEY -> LAND -> DONE
        self.state = "TAKEOFF"
        self.wp_idx = 0
        self.target_altitude = SURVEY_ALTITUDE_M
        self.home_xy = (-18.0, -12.0)

        self.prev_xy: Optional[Tuple[float, float]] = None
        self.vx = 0.0
        self.vy = 0.0

    def _update_velocity(self, x: float, y: float, dt: float) -> None:
        if self.prev_xy is not None and dt > 0:
            raw_vx = (x - self.prev_xy[0]) / dt
            raw_vy = (y - self.prev_xy[1]) / dt
            alpha = 0.25
            self.vx = (1.0 - alpha) * self.vx + alpha * raw_vx
            self.vy = (1.0 - alpha) * self.vy + alpha * raw_vy
        self.prev_xy = (x, y)

    def _compute_guidance(
        self, x: float, y: float, z: float, yaw: float
    ) -> Tuple[float, float, float, float]:
        """Compute (roll_ref, pitch_ref, yaw_ref, target_altitude) from mission state."""
        if self.state == "TAKEOFF":
            if z >= SURVEY_ALTITUDE_M - 0.35:
                self.state = "SURVEY"
                print(f"[Survey] Reached {z:.2f}m altitude. Starting aerial grid ({len(SURVEY_WAYPOINTS)} waypoints).")
            return 0.0, 0.0, 0.0, SURVEY_ALTITUDE_M

        if self.state == "LAND":
            ex = self.home_xy[0] - x
            ey = self.home_xy[1] - y
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            e_fwd = cos_y * ex + sin_y * ey
            e_left = -sin_y * ex + cos_y * ey
            v_fwd = cos_y * self.vx + sin_y * self.vy
            v_left = -sin_y * self.vx + cos_y * self.vy

            pitch_ref = clamp(-(0.45 * e_fwd - 0.55 * v_fwd), -0.5, 0.5)
            roll_ref = clamp(0.45 * e_left - 0.55 * v_left, -0.5, 0.5)

            self.target_altitude = max(0.05, self.target_altitude - 0.012)
            if z <= 0.16 and self.target_altitude <= 0.10:
                self.state = "DONE"
                print("[Survey] Touchdown complete on helipad.")
            return roll_ref, pitch_ref, 0.0, self.target_altitude

        if self.state == "DONE":
            return 0.0, 0.0, 0.0, 0.0

        # SURVEY state
        tx, ty = SURVEY_WAYPOINTS[self.wp_idx]
        ex = tx - x
        ey = ty - y
        dist = math.hypot(ex, ey)

        if dist < 1.35:
            print(f"[Survey] Waypoint {self.wp_idx + 1}/{len(SURVEY_WAYPOINTS)} reached ({tx:.1f}, {ty:.1f}).")
            self.wp_idx += 1
            if self.wp_idx >= len(SURVEY_WAYPOINTS):
                self.state = "LAND"
                self.target_altitude = SURVEY_ALTITUDE_M
                print("[Survey] Survey grid complete. Descending to helipad...")
                return 0.0, 0.0, 0.0, self.target_altitude
            tx, ty = SURVEY_WAYPOINTS[self.wp_idx]
            ex = tx - x
            ey = ty - y
            dist = math.hypot(ex, ey)

        target_yaw = math.atan2(ey, ex) if dist > 1.3 else yaw
        yaw_err = wrap_angle(target_yaw - yaw)

        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        v_fwd = cos_y * self.vx + sin_y * self.vy
        v_left = -sin_y * self.vx + cos_y * self.vy

        # Turn-then-fly guidance (prevents roll/yaw cross-coupling during 90-deg turns):
        # 1) If misaligned by > 18 deg, slow/brake and rotate smoothly in place.
        # 2) Once aligned, fly forward toward the waypoint while damping lateral drift.
        if abs(yaw_err) > 0.32:
            desired_v_fwd = 0.0
            yaw_ref = clamp(0.85 * yaw_err, -0.55, 0.55)
        else:
            desired_v_fwd = clamp(0.90 * dist, 0.0, 2.6)
            yaw_ref = clamp(0.85 * yaw_err, -0.45, 0.45)

        # Negative pitch_ref tilts nose down (+X forward); positive roll_ref damps rightward drift
        pitch_ref = clamp(-1.35 * (desired_v_fwd - v_fwd), -2.3, 2.3)
        roll_ref = clamp(0.45 * (0.0 - v_left), -0.55, 0.55)

        return roll_ref, pitch_ref, yaw_ref, SURVEY_ALTITUDE_M

    def _actuate_motors(
        self,
        roll: float,
        pitch: float,
        roll_vel: float,
        pitch_vel: float,
        yaw_vel: float,
        altitude: float,
        roll_ref: float,
        pitch_ref: float,
        yaw_ref: float,
        target_alt: float,
    ) -> None:
        if self.state == "DONE":
            for prop in self.propellers:
                prop.setVelocity(0.0)
            return

        roll_input = K_ROLL_P * clamp(roll, -1.0, 1.0) + roll_vel + roll_ref
        pitch_input = K_PITCH_P * clamp(pitch, -1.0, 1.0) + pitch_vel + pitch_ref
        yaw_input = K_YAW_P * (yaw_ref - yaw_vel)
        clamped_alt_diff = clamp(target_alt - altitude + K_VERTICAL_OFFSET, -1.0, 1.0)
        vertical_input = K_VERTICAL_P * (clamped_alt_diff ** 3)

        m1 = K_VERTICAL_THRUST + vertical_input + yaw_input + pitch_input + roll_input
        m2 = K_VERTICAL_THRUST + vertical_input - yaw_input + pitch_input - roll_input
        m3 = K_VERTICAL_THRUST + vertical_input - yaw_input - pitch_input + roll_input
        m4 = K_VERTICAL_THRUST + vertical_input + yaw_input - pitch_input - roll_input

        self.propellers[0].setVelocity(clamp(-m1, -570.0, 570.0))
        self.propellers[1].setVelocity(clamp(m2, -570.0, 570.0))
        self.propellers[2].setVelocity(clamp(m3, -570.0, 570.0))
        self.propellers[3].setVelocity(clamp(-m4, -570.0, 570.0))

    def _process_camera(
        self,
        drone_xyz: Tuple[float, float, float],
        drone_rpy: Tuple[float, float, float],
        gimbal_pitch: float,
        sim_time: float,
    ) -> None:
        raw = self.camera.getImage()
        if not raw:
            return
        rgb = raw_bgra_to_rgb(raw, self.cam_w, self.cam_h)

        if self.detector_mode == "recognition":
            detections = LitterDetector.from_webots_recognition(self.camera)
        else:
            detections = self.detector.detect(rgb, altitude_m=drone_xyz[2])

        projected = []
        if detections:
            prev_count = len(self.mapper.clusters)
            projected = self.mapper.update(
                detections=detections,
                img_w=self.cam_w,
                img_h=self.cam_h,
                fov_rad=self.cam_fov,
                drone_xyz=drone_xyz,
                drone_rpy=drone_rpy,
                gimbal_pitch=gimbal_pitch,
                sim_time_s=sim_time,
                rgb_frame=rgb,
                frames_dir=self.frames_dir,
            )
            if len(self.mapper.clusters) > prev_count:
                newest = self.mapper.clusters[-1]
                print(
                    f"[Detect t={sim_time:5.1f}s] New litter candidate #{newest.waste_id}: "
                    f"{newest.cls} at ({newest.x:.2f}m, {newest.y:.2f}m) [{newest.zone}]"
                )

        if self.record_video and (sim_time - self._last_video_sample_s >= 0.5):
            import json
            os.makedirs(self.video_dir, exist_ok=True)
            self._last_video_sample_s = sim_time
            self._video_idx += 1
            v_img = os.path.join(self.video_dir, f"cam_{self._video_idx:04d}.png")
            save_annotated_frame(rgb, projected, v_img, sim_time)
            confirmed = self.mapper.confirmed_clusters()
            rec = {
                "idx": self._video_idx,
                "t": round(sim_time, 2),
                "x": round(drone_xyz[0], 3),
                "y": round(drone_xyz[1], 3),
                "z": round(drone_xyz[2], 3),
                "yaw": round(drone_rpy[2], 3),
                "state": self.state,
                "confirmed": [
                    {"id": i + 1, "cls": c.cls, "x": round(c.x, 3), "y": round(c.y, 3)}
                    for i, c in enumerate(confirmed)
                ],
            }
            with open(os.path.join(self.video_dir, "telemetry.jsonl"), "a", encoding="utf-8") as tf:
                tf.write(json.dumps(rec) + "\n")

        if self.detector_mode == "hybrid":
            gt_dets = LitterDetector.from_webots_recognition(self.camera)
            if gt_dets:
                self.gt_mapper.update(
                    detections=gt_dets,
                    img_w=self.cam_w,
                    img_h=self.cam_h,
                    fov_rad=self.cam_fov,
                    drone_xyz=drone_xyz,
                    drone_rpy=drone_rpy,
                    gimbal_pitch=gimbal_pitch,
                    sim_time_s=sim_time,
                )

    def _finalize_mission(self, duration_s: float) -> None:
        gt_items = None
        if self.detector_mode == "hybrid" and self.gt_mapper.clusters:
            gt_items = [
                {"x": c.x, "y": c.y, "cls": c.cls}
                for c in self.gt_mapper.confirmed_clusters()
            ]

        paths = self.mapper.export_all(
            output_dir=self.output_dir,
            flight_path=self.flight_path,
            mission_meta={
                "duration_s": round(duration_s, 2),
                "altitude_m": SURVEY_ALTITUDE_M,
                "detector_mode": self.detector_mode,
                "waypoints_completed": self.wp_idx,
            },
            gt_items=gt_items,
        )
        confirmed = self.mapper.confirmed_clusters()
        print("=" * 64)
        print(f"SURVEY COMPLETE | Confirmed Waste Locations: {len(confirmed)}")
        for k, v in paths.items():
            print(f"  {k.upper():5s}: {v}")
        print("=" * 64)

    def run(self) -> None:
        print(f"[Controller] Drone Litter Survey started (mode='{self.detector_mode}').")
        step_count = 0
        dt = self.time_step / 1000.0
        exported = False
        movie_started = False

        if os.environ.get("RECORD_WEBOTS_3D", "0") == "1" and hasattr(self.robot, "movieStartRecording"):
            try:
                os.makedirs(self.output_dir, exist_ok=True)
                movie_path = os.path.join(self.output_dir, "webots_3d_raw.mp4")
                self.robot.movieStartRecording(movie_path, 960, 540, 0, 85, 4, False)
                movie_started = True
                print(f"[Video] Started Webots 3D movie recording -> {movie_path}")
            except Exception as exc:
                print(f"[Video] Webots movieStartRecording unavailable: {exc}")

        while self.robot.step(self.time_step) != -1:
            sim_time = self.robot.getTime()
            if sim_time < 0.5:
                continue

            roll, pitch, yaw = self.imu.getRollPitchYaw()
            roll_vel, pitch_vel, yaw_vel = self.gyro.getValues()
            x, y, z = self.gps.getValues()
            self._update_velocity(x, y, dt)

            if self.state in ("SURVEY", "LAND") and (abs(roll) > 1.3 or abs(pitch) > 1.3):
                print(f"[Error t={sim_time:5.1f}s] Attitude upset detected; exporting collected data.", flush=True)
                self.state = "DONE"

            if step_count % 250 == 0:
                print(
                    f"[Telemetry t={sim_time:5.1f}s] state={self.state} wp={self.wp_idx} "
                    f"pos=({x:6.2f},{y:6.2f},{z:5.2f}) rpy=({roll:+.2f},{pitch:+.2f},{yaw:+.2f})",
                    flush=True,
                )

            # Stabilize camera gimbal toward nadir survey angle
            self.cam_roll_motor.setPosition(clamp(-roll, -0.45, 0.45))
            self.cam_pitch_motor.setPosition(clamp(GIMBAL_TARGET_PITCH - pitch, -0.45, 1.65))
            self.cam_yaw_motor.setPosition(0.0)
            gimbal_pitch = self.cam_pitch_sensor.getValue()

            key = self.keyboard.getKey()
            if key == ord("E"):
                print("[Controller] Manual export requested ('E'). Landing now...")
                self.state = "LAND"

            roll_ref, pitch_ref, yaw_ref, target_alt = self._compute_guidance(x, y, z, yaw)
            self._actuate_motors(
                roll, pitch, roll_vel, pitch_vel, yaw_vel, z,
                roll_ref, pitch_ref, yaw_ref, target_alt,
            )

            if step_count % 15 == 0 and self.state in ("SURVEY", "LAND"):
                self.flight_path.append((x, y, z))

            if (
                self.state == "SURVEY"
                and z >= SURVEY_ALTITUDE_M - 1.2
                and step_count % DETECTION_INTERVAL_STEPS == 0
            ):
                self._process_camera((x, y, z), (roll, pitch, yaw), gimbal_pitch, sim_time)

            if self.state == "DONE" and not exported:
                self._finalize_mission(sim_time)
                exported = True
                break

            step_count += 1

        if not exported:
            self._finalize_mission(self.robot.getTime())

        if movie_started and hasattr(self.robot, "movieStopRecording"):
            try:
                self.robot.movieStopRecording()
                while not self.robot.movieIsReady():
                    if self.robot.step(self.time_step) == -1:
                        break
                print("[Video] Webots 3D movie saved.")
            except Exception:
                pass


if __name__ == "__main__":
    controller = DroneLitterSurveyController()
    controller.run()
