# Project Submission Report

## 1. Team Details

| Field | Details |
| :--- | :--- |
| **Question No.** | `11` |
| **Project Title** | Simulate a drone surveying a public park or beach. Use object detection to identify litter in camera images and create a map of detected waste locations. |
| **Environment / Platform** | Webots R2025a Simulator, Python 3.14, Windows 11 |

| Member | Name | Roll No. |
| :--- | :--- | :--- |
| **Member 1** | Markanda Meher | `206126020` |
| **Member 2** | Nikhil | `206126021` |
| **Member 3** | Vivek Kumar | `306426001` |

---

## 2. Problem Statement

Public parks and beaches often have scattered waste such as plastic bottles, drink cans, plastic bags, cardboard boxes, and coffee cups. Checking large outdoor areas manually takes time. This project simulates a drone in Webots that flies over a park and beach, uses camera-based object detection to spot litter on the ground, estimates each item's position, and saves a map of all detected waste locations.

---

## 3. Tools Used & Environment

- **Simulator**: Webots R2025a (3D park/beach world, physics, and drone sensors)
- **Drone Model**: DJI Mavic 2 Pro (`Mavic2Pro` PROTO with GPS, IMU, gyro, and camera)
- **Programming Language**: Python 3.14
- **Python Libraries**: `numpy`, `scipy`, `pillow`, `matplotlib` (with optional `opencv-python` / `ultralytics` YOLO support)
- **Platform**: Windows 11, Git / GitHub

---

## 4. Design

1. **Simulation World (`worlds/beach_park_survey.wbt`)**: A `60 m × 40 m` area containing ocean water, sandy beach, a wooden boardwalk, and park grass. It includes trees, benches, waste bins, lamp posts, beach towels, umbrellas, and 20 litter items defined using 5 PROTO files in `protos/` (`LitterBottle`, `LitterCan`, `LitterBag`, `LitterBox`, `LitterCup`). The Mavic 2 Pro starts on a helipad at `(-18, -12)` with an orange/yellow top frame so it is easy to identify.
2. **Drone Flight Controller (`controllers/drone_litter_survey/drone_litter_survey.py`)**: Takes off to `7.5 m` height, tilts the camera downward, follows 11 waypoints in a simple back-and-forth (lawnmower) pattern over the beach and park, and lands back on the helipad.
3. **Object Detection (`controllers/drone_litter_survey/detector.py`)**: Reads `640×480` camera images and detects the 5 litter types using HSV color ranges, pixel area limits, and border filtering so large objects such as beach towels, benches, and ocean water are ignored. Webots `Recognition` can also be used to check accuracy.
4. **Waste Location Mapping (`controllers/drone_litter_survey/mapper.py`)**: Converts each detected object's pixel center into a ground `(X, Y)` coordinate using the drone's GPS, orientation, and camera tilt. Nearby detections across frames are grouped into a single point so items are not counted twice, and the final map, report, and CSV/JSON files are saved.

---

## 5. Simulation Output

- **Detected Waste Items**: `20` (`10` in Beach, `10` in Park)
- **Count by Type**: `4` Plastic Bottles, `5` Aluminum Cans, `4` Plastic Bags, `3` Cardboard Boxes, `4` Coffee Cups
- **Flight Time & Height**: `277.38 s` at `7.5 m` height
- **Match with World Objects**: `100.0%` Precision, `100.0%` Recall, `0.031 m` Mean Position Error

---

## 6. Procedures to Run the Project

1. Install **Webots R2025a** and Python 3, then run `pip install -r requirements.txt`.
2. Set your Python executable path in Webots under **Tools → Preferences → General**.
3. Open [beach_park_survey.wbt](file:///c:/Projects/Drone/worlds/beach_park_survey.wbt) in Webots and click **Play**.
4. Wait for the drone to complete the 11-waypoint flight and land on the helipad (or press `E` to land early).
5. Open `output/` to view [waste_map.png](file:///c:/Projects/Drone/output/waste_map.png), [waste_report.html](file:///c:/Projects/Drone/output/waste_report.html), [detections.csv](file:///c:/Projects/Drone/output/detections.csv), [detections.json](file:///c:/Projects/Drone/output/detections.json), [demo_video.mp4](file:///c:/Projects/Drone/output/demo_video.mp4), and `frames/`.

---

## 7. Project Files

- [worlds/beach_park_survey.wbt](file:///c:/Projects/Drone/worlds/beach_park_survey.wbt) — Webots beach and park world file
- `protos/Litter{Bottle,Can,Bag,Box,Cup}.proto` — 3D models for the 5 waste item types
- [controllers/drone_litter_survey/drone_litter_survey.py](file:///c:/Projects/Drone/controllers/drone_litter_survey/drone_litter_survey.py) — Main Webots controller for takeoff, waypoints, and landing
- [controllers/drone_litter_survey/detector.py](file:///c:/Projects/Drone/controllers/drone_litter_survey/detector.py) — Camera image litter detector
- [controllers/drone_litter_survey/mapper.py](file:///c:/Projects/Drone/controllers/drone_litter_survey/mapper.py) — Ground coordinate mapping, grouping, and file export
- `scripts/verify_pipeline.py`, `build_demo_video.py`, `build_docs.py` — Offline check, demo video script, and PDF generator
- [README.md](file:///c:/Projects/Drone/README.md) & [requirements.txt](file:///c:/Projects/Drone/requirements.txt) — Setup instructions and required Python packages

---

## 8. Contribution of Team Members

- **Markanda Meher (`206126020`)**: Implemented the drone flight controller, camera litter detection script, and waste location mapping outputs.
- **Nikhil (`206126021`)**: Designed the Webots beach and park world, custom litter models, drone visibility frame, and project documentation.
- **Vivek Kumar (`306426001`)**: Helped in initial project planning, and understanding the softwares used.
