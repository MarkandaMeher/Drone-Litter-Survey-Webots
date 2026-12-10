# Drone Litter Survey & Waste Mapping (Webots)

Simulation of an autonomous **DJI Mavic 2 Pro** drone in **Webots R2025a** surveying a public beach and park, identifying litter in onboard camera images using object detection, and creating a map of detected waste locations.

---

## Project Structure

```text
Drone/
├── worlds/
│   └── beach_park_survey.wbt          # Webots R2025a Beach & Public Park world
├── protos/
│   ├── LitterBottle.proto             # Plastic water bottle
│   ├── LitterCan.proto                # Aluminum beverage can
│   ├── LitterBag.proto                # Crumpled plastic bag
│   ├── LitterBox.proto                # Cardboard box
│   └── LitterCup.proto                # Disposable coffee cup
├── controllers/
│   └── drone_litter_survey/
│       ├── drone_litter_survey.py     # Flight controller & survey grid navigation
│       ├── detector.py                # Camera image litter object detector
│       └── mapper.py                  # Ground coordinate projection, clustering & export
├── docs/
│   └── Project_Submission_Report.pdf  # Project submission report
├── output/
│   ├── waste_map.png                  # Geo-located waste map & hotspot density
│   ├── waste_report.html              # Interactive HTML waste report
│   ├── detections.csv                 # Detected waste inventory (CSV)
│   ├── detections.json                # Detected waste inventory (JSON)
│   ├── demo_video.mp4                 # Demo video (< 2 minutes)
│   └── frames/                        # Annotated camera detection snapshots
├── requirements.txt
└── README.md
```

---

## How to Run in Webots

1. Install **Webots R2025a** from [cyberbotics.com](https://cyberbotics.com/) and Python 3.10+.
2. Install required Python packages:
   ```bash
   pip install -r requirements.txt
   ```
3. Configure your Python executable in Webots under **Tools → Preferences → General → Python command**.
4. Open `worlds/beach_park_survey.wbt` in Webots and click **Play**.
5. The drone takes off to `7.5 m`, flies the 11-waypoint lawnmower grid over the beach and park, lands back on the helipad, and writes all outputs to `output/` (press `E` in the 3D view at any time to land and export early).

---

## Output Files

- `output/waste_map.png` — Top-down map of the beach, boardwalk, and park showing flight trajectory, waste pins (`#1`–`#20`), hotspot density, and category counts.
- `output/waste_report.html` — Interactive dashboard with category filters, hoverable map pins, and detection table.
- `output/detections.csv` & `output/detections.json` — Coordinates, categories, zones, and confidence scores.
- `output/frames/*.png` — Annotated camera images saved when each litter item is first spotted.
- `output/demo_video.mp4` — `< 2 minute` demonstration video of the survey and waste map.
