# Project Submission Report

## 1. Team Details & Project Identification

| Field | Details |
| :--- | :--- |
| **Question No.** | `[Insert Assigned Question No.]` |
| **Project Title** | Simulate a drone surveying a public park or beach. Use object detection to identify litter in camera images and create a map of detected waste locations. |
| **Simulator / Platform** | Cyberbotics Webots R2025a (Windows 11, Python 3.14) |

| Role | Student Name | Roll Number |
| :--- | :--- | :--- |
| **Member 1** | Markanda Meher | `206126020` |
| **Member 2** | Nikhil | `206126021` |
| **Member 3** | Vivek Kumar | `306426001` |

---

## 2. Problem Statement

Public beaches and coastal parks accumulate scattered litter such as plastic bottles, aluminum cans, plastic bags, cardboard boxes, and disposable coffee cups. Manual ground inspection across wide sandy and grassy terrains is slow and labor-intensive. This project simulates an autonomous quadcopter drone in Webots that surveys a public beach and park, detects litter items in onboard camera imagery using computer vision object detection, geo-localizes each item in 3D world coordinates, deduplicates repeated frame detections, and produces a geo-located waste map, interactive report, and cleanup inventory.

---

## 3. Tools Used & Environment / Platform

- **3D Robotics Simulator**: Cyberbotics **Webots R2025a** (ODE rigid-body physics, PBR HDR rendering, `Camera` + `Recognition`, `GPS`, `InertialUnit`, `Gyro`, `Compass`)
- **Drone Model**: **DJI Mavic 2 Pro** (`Mavic2Pro.proto`) extended with an enlarged high-visibility safety-orange survey shell (`bodySlot`, `~1.30 m` wingspan)
- **Programming Language**: **Python 3.14** (64-bit)
- **AI / CV / Math Libraries**: `numpy`, `scipy`, `pillow`, `matplotlib` (with optional `opencv-python` and `ultralytics` YOLOv8 support)
- **Media & Documentation**: `ffmpeg` (demo video encoding), `reportlab` (PDF generation), HTML5 Canvas (interactive dashboard)
- **Version Control & OS**: Windows 11, Git & GitHub

---

## 4. System Design & Methodology

### 4.1 3D World & Custom Litter PROTOs (`worlds/beach_park_survey.wbt`, `protos/Litter*.proto`)
- **Terrain (`60 m × 40 m`)**: Ocean water (`y < -15 m`), Sandy Beach (`SandyGround`), Wooden Boardwalk with side curbs (`y ∈ [-0.8, 0.8]`), and Public Park (`Grass`).
- **Environmental Props & Distractors**: Palm/oak/birch/pine trees (`SimpleTree`), park benches (`Bench`), waste bins (`PublicBin`), lamp posts, coastal rocks, colorful beach towels, and beach umbrellas.
- **20 Enlarged Litter Objects**: Custom PROTOs (`LitterBottle`, `LitterCan`, `LitterBag`, `LitterBox`, `LitterCup`) with PBR materials and `recognitionColors`.

### 4.2 Path Planning & Flight Control (`controllers/drone_litter_survey/drone_litter_survey.py`)
- **Boustrophedon Coverage Grid**: 5 East–West passes (`y = -11.5, -5.5, 0.5, 6.5, 12.5`) across `x ∈ [-16.5, 16.5]` at `7.5 m` altitude (`8.20 m` camera ground swath, `~27%` overlap).
- **Turn-then-Fly Outer Loop + Inner PID**: Rotates cleanly when heading error `> 18°` to prevent yaw/roll cross-coupling, then cruises forward using PD roll/pitch/yaw stabilization and cubic vertical altitude control around hover baseline (`K_VERTICAL_THRUST = 68.5`).
- **Active Gimbal Stabilization**: Holds camera pitch near `1.48 rad` (`~85°` downward nadir) while compensating for drone roll/pitch.

### 4.3 AI / Computer Vision Litter Detection (`controllers/drone_litter_survey/detector.py`)
- **HSV Color-Space Segmentation**: Converts `640×480` RGB frames to HSV and applies 5 calibrated class masks (robust to sunlit sand vs. shaded grass and PBR gamma shift).
- **Morphological Filtering & Scale/Border Guards**: Binary opening/closing removes speckles; altitude-scaled area bounds `(8.0 / altitude_m)^2` and `12 px` border exclusion eliminate false positives from large towels, umbrellas, benches, and ocean edges.
- **Non-Maximum Suppression (NMS)** (`IoU < 0.35`) merges overlapping detections; optional **YOLOv8** (`mode="yolo"`) and **Webots Recognition** (`mode="recognition"`) backends are built in.

### 4.4 3D Geo-Localization & Waste Mapping (`controllers/drone_litter_survey/mapper.py`)
- **Ray-Ground Projection**: Transforms pinhole camera rays through live gimbal pitch and IMU `roll, pitch, yaw` Euler matrices onto `z = 0.04 m`.
- **Spatial Clustering & KDE Map**: Merges detections within `1.25 m` (`>= 3` observations) into unique waste pins, computes 2D Gaussian KDE hotspot density, and exports `waste_map.png`, `waste_report.html`, `detections.csv`, `detections.json`, and `frames/*.png`.

---

## 5. Execution Procedures

1. Install **Webots R2025a** and Python 3.10+, then run `pip install -r requirements.txt`.
2. Configure Webots Python command under **Tools → Preferences → General**.
3. Open [beach_park_survey.wbt](file:///c:/Projects/Drone/worlds/beach_park_survey.wbt) in Webots and click **Play**.
4. Wait for the drone to complete the 11-waypoint grid and land on the helipad (or press `E` to land and export early).
5. View generated results in `output/`: `waste_map.png`, `waste_report.html`, `detections.csv`, `detections.json`, `demo_video.mp4`, and `frames/`.
6. Optional offline check without launching Webots: `python scripts/verify_pipeline.py`.

---

## 6. Team Member Contributions

- **Markanda Meher (`206126020`)**: Designed the beach/boardwalk/park 3D environment (`beach_park_survey.wbt`), authored the 5 enlarged `Litter*.proto` models and the `Mavic2Pro.bodySlot` high-visibility survey drone shell, coordinated final integration testing, and managed documentation & GitHub publishing.
- **Nikhil (`206126021`)**: Designed and tuned the autonomous flight controller (`drone_litter_survey.py`), including the Boustrophedon coverage path planner, turn-then-fly guidance logic, cubic altitude + PD attitude PID loops, and 3-axis camera gimbal stabilization.
- **Vivek Kumar (`306426001`)**: Implemented the computer vision object detection pipeline (`detector.py`), 3D pinhole ray-to-ground geo-localization and spatial clustering (`mapper.py`), Gaussian KDE waste map, interactive HTML report, and automated verification/video tooling.
