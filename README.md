# Autonomous Drone Litter Survey & Waste Mapping (Webots)

An end-to-end **Webots** simulation of an autonomous **DJI Mavic 2 Pro** drone surveying a coastal **Public Park & Sandy Beach**, identifying discarded litter in onboard camera images via computer vision object detection, geo-localizing each item in 3D world coordinates, and generating a **Geo-Located Waste Map** and **Interactive Survey Report**.

---

## Project Structure

```text
Drone/
├── worlds/
│   └── beach_park_survey.wbt          # Webots R2025a Beach & Public Park world
├── protos/
│   ├── LitterBottle.proto             # Plastic water bottle (recognition-enabled)
│   ├── LitterCan.proto                # Aluminum beverage can (recognition-enabled)
│   ├── LitterBag.proto                # Crumpled plastic bag (recognition-enabled)
│   ├── LitterBox.proto                # Flattened cardboard box (recognition-enabled)
│   └── LitterCup.proto                # Disposable coffee cup (recognition-enabled)
├── controllers/
│   └── drone_litter_survey/
│       ├── drone_litter_survey.py     # Autonomous flight PID + survey grid controller
│       ├── detector.py                # CV / YOLO / Webots Recognition litter detector
│       └── mapper.py                  # 3D ray-ground projection, clustering & map export
├── scripts/
│   ├── verify_pipeline.py             # Offline scene validation & end-to-end CV/map test
│   ├── build_demo_video.py            # Generates <2 min HD demo_video.mp4 from stream
│   └── build_docs.py                  # Generates Project Submission & Viva PDFs
├── docs/
│   ├── Project_Submission_Report.pdf  # Formal submission report (Team, Design, Tools, Results)
│   ├── Project_Submission_Report.md
│   ├── Viva_And_Technical_Guide.pdf   # Step-by-step AI/ML, Path Planning & Viva Q&A
│   └── Viva_And_Technical_Guide.md
├── output/                            # Generated after survey (map, HTML report, video, CSV/JSON)
├── requirements.txt
└── README.md
```

---

## Features

1. **Realistic Coastal Park & Beach World (`worlds/beach_park_survey.wbt`)**
   - Four terrain zones: **Ocean Water**, **Sandy Beach**, **Boardwalk**, and **Public Park Grass**.
   - Non-litter distractors: palm/oak/pine trees, park benches, public waste bins, and colorful beach towels (used to verify area/shape filtering against false positives).
   - **20 scattered litter items** across 5 waste categories (`plastic_bottle`, `aluminum_can`, `plastic_bag`, `cardboard_box`, `coffee_cup`).

2. **Autonomous Drone Flight & Gimbal Stabilization (`drone_litter_survey.py`)**
   - Vertical takeoff from the launch helipad (`-18, -12`) to `7.5 m` survey altitude.
   - Boustrophedon (lawnmower) survey grid covering `x ∈ [-16.5, 16.5]`, `y ∈ [-11.5, 12.5]` with camera gimbal stabilized at ~`85°` downward pitch.
   - Autonomous return-to-home and landing on the helipad (or press `E` in the Webots 3D window to land and export early).

3. **Object Detection (`detector.py`)**
   - **`hybrid` (default)**: Runs real image-based computer vision detection (`cv`) on RGB camera frames while using Webots `Recognition` purely as ground truth to compute Precision, Recall, F1, and Localization Error.
   - **`cv`**: Pure image-based HSV + morphological + geometric scale/aspect-ratio classifier (uses OpenCV if installed, or NumPy + SciPy fallback).
   - **`yolo`**: Optional Ultralytics YOLOv8 backend (`LITTER_DETECTOR_MODE=yolo`, `YOLO_WEIGHTS=path/to/best.pt`).
   - **`recognition`**: Uses Webots native `Camera.getRecognitionObjects()`.

4. **3D Geo-Localization & Waste Mapping (`mapper.py`)**
   - Projects each 2D bounding-box centroid `(u, v)` through pinhole intrinsics, live gimbal pitch (`camera pitch sensor`), and drone attitude (`InertialUnit` roll/pitch/yaw + `GPS`) onto the ground plane.
   - Clusters multi-frame observations into deduplicated waste pins and outputs:
     - `output/waste_map.png` — Top-down terrain map with flight path, waste density heatmap, category markers, and accuracy summary.
     - `output/waste_report.html` — Interactive HTML dashboard with category filters, hoverable map pins, inventory table, and links to annotated detection snapshots.
     - `output/demo_video.mp4` — `< 2 minute` HD demo video (built with `python scripts/build_demo_video.py` after running with `RECORD_DEMO_VIDEO=1`).
     - `output/detections.csv` & `output/detections.json` — Structured waste inventory.
     - `output/frames/*.png` — Annotated camera snapshots at first detection.

---

## Running in Webots

1. Install **Webots R2025a** (already installed at `%LOCALAPPDATA%\Programs\Webots`) from [cyberbotics.com](https://cyberbotics.com/).
2. Install Python dependencies in the Python interpreter configured for Webots (**Tools -> Preferences -> General -> Python command**):
   ```bash
   pip install -r requirements.txt
   ```
3. Open `worlds/beach_park_survey.wbt` in Webots and click **Play**.
4. Once the drone completes the survey grid and lands on the helipad, inspect the generated files in `output/`.

---

## Running Offline Verification

You can validate all `.wbt`/`.proto` files and run an end-to-end synthetic aerial survey simulation (testing CV detection, 3D ray-ground projection, clustering, and map/report export) without launching Webots:

```bash
python scripts/verify_pipeline.py
```
