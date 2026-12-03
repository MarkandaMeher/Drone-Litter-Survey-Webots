"""
Generate polished Project Submission Report & Viva Guide PDFs using ReportLab.
Reads live metrics from output/detections.json when available.
"""

from __future__ import annotations

import json
import os
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import cm
from reportlab.platypus import (
    SimpleDocTemplate,
    Paragraph,
    Spacer,
    Table,
    TableStyle,
    Image as RLImage,
    PageBreak,
)

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DOCS_DIR = os.path.join(ROOT, "docs")
OUT_DIR = os.path.join(ROOT, "output")


def load_summary() -> dict:
    jpath = os.path.join(OUT_DIR, "detections.json")
    if os.path.isfile(jpath):
        with open(jpath, "r", encoding="utf-8") as f:
            return json.load(f)
    return {"summary": {}, "detections": []}


def styled_table(data, col_widths=None, header_bg="#0f172a"):
    t = Table(data, colWidths=col_widths, repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor(header_bg)),
        ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
        ("FONTNAME", (0, 0), (-1, 0), "Helvetica-Bold"),
        ("FONTSIZE", (0, 0), (-1, 0), 9.5),
        ("FONTNAME", (0, 1), (-1, -1), "Helvetica"),
        ("FONTSIZE", (0, 1), (-1, -1), 9),
        ("ALIGN", (0, 0), (-1, -1), "LEFT"),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f1f5f9")]),
        ("GRID", (0, 0), (-1, -1), 0.5, colors.HexColor("#cbd5e1")),
        ("TOPPADDING", (0, 0), (-1, -1), 5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 5),
        ("LEFTPADDING", (0, 0), (-1, -1), 7),
        ("RIGHTPADDING", (0, 0), (-1, -1), 7),
    ]))
    return t


def build_submission_pdf(data: dict) -> str:
    os.makedirs(DOCS_DIR, exist_ok=True)
    pdf_path = os.path.join(DOCS_DIR, "Project_Submission_Report.pdf")
    doc = SimpleDocTemplate(
        pdf_path, pagesize=A4,
        leftMargin=1.8 * cm, rightMargin=1.8 * cm,
        topMargin=1.6 * cm, bottomMargin=1.6 * cm,
        title="Autonomous Drone Litter Survey - Project Submission Report",
    )
    styles = getSampleStyleSheet()
    h1 = ParagraphStyle("H1", parent=styles["Heading1"], fontSize=17, textColor=colors.HexColor("#0f172a"), spaceAfter=6)
    h2 = ParagraphStyle("H2", parent=styles["Heading2"], fontSize=12.5, textColor=colors.HexColor("#0369a1"), spaceBefore=10, spaceAfter=4)
    body = ParagraphStyle("Body", parent=styles["Normal"], fontSize=9.8, leading=14, textColor=colors.HexColor("#1e293b"))
    sub = ParagraphStyle("Sub", parent=styles["Normal"], fontSize=10.5, textColor=colors.HexColor("#475569"), spaceAfter=10)

    summary = data.get("summary", {})
    ev = summary.get("evaluation", {})
    by_class = summary.get("by_class", {})
    by_zone = summary.get("by_zone", {})

    story = []
    story.append(Paragraph("Autonomous Drone Litter Survey &amp; Waste Location Mapping", h1))
    story.append(Paragraph("Webots Robotics Simulation &amp; Computer Vision Project Submission Report", sub))

    # 1. Team Details & Question Info
    story.append(Paragraph("1. Team Details &amp; Project Identification", h2))
    meta_tbl = styled_table([
        ["Field", "Details"],
        ["Question No.", "[Insert Assigned Question No.]"],
        ["Project Title", "Simulate a drone surveying a public park or beach. Use object detection to identify litter in camera images and create a map of detected waste locations."],
        ["Simulator / Platform", "Cyberbotics Webots R2025a (Windows 11, Python 3.14)"],
    ], col_widths=[4.2 * cm, 13.0 * cm])
    story.append(meta_tbl)
    story.append(Spacer(1, 8))

    team_tbl = styled_table([
        ["Role", "Student Name", "Roll Number", "Primary Contribution"],
        ["Member 1", "Markanda Meher", "206126020", "Webots 3D World & Custom Litter PROTO Modeling, Drone Visibility Shell, Project Integration & GitHub"],
        ["Member 2", "Nikhil", "206126021", "Autonomous Flight PID Controller, Boustrophedon Path Planning & Gimbal Stabilization"],
        ["Member 3", "Vivek Kumar", "306426001", "CV Litter Object Detection Pipeline, 3D Geo-Localization, Spatial Clustering & Waste Mapping/Reports"],
    ], col_widths=[2.1 * cm, 3.6 * cm, 2.8 * cm, 8.7 * cm], header_bg="#0369a1")
    story.append(team_tbl)

    # 2. Problem Statement
    story.append(Paragraph("2. Problem Statement", h2))
    story.append(Paragraph(
        "Public beaches and coastal parks accumulate scattered litter such as plastic bottles, aluminum cans, "
        "plastic bags, cardboard cartons, and disposable coffee cups. Manual ground surveys are slow and "
        "labor-intensive across wide sandy and grassy terrains. The objective of this project is to simulate "
        "an autonomous quadcopter drone in Webots that systematically surveys a coastal park and beach environment, "
        "identifies litter items from onboard camera imagery using computer vision object detection, converts 2D "
        "image detections into 3D world coordinates, deduplicates multi-frame sightings, and generates an actionable "
        "geo-located waste map and inspection report for cleanup crews.",
        body,
    ))

    # 3. Tools & Environment
    story.append(Paragraph("3. Tools Used &amp; Environment / Platform", h2))
    tools_tbl = styled_table([
        ["Component", "Technology / Version", "Purpose"],
        ["3D Physics Simulator", "Cyberbotics Webots R2025a", "Rigid-body aerodynamics, ODE physics, PBR HDR rendering, sensor simulation"],
        ["Drone Platform", "DJI Mavic 2 Pro PROTO", "Quadcopter airframe with 4 propellers, GPS, IMU, Gyro, 3-axis camera gimbal"],
        ["Programming Language", "Python 3.14 (64-bit)", "Flight control, computer vision, 3D geometry, data export"],
        ["Vision & Math Libraries", "NumPy, SciPy, Pillow, OpenCV/YOLOv8 (opt.)", "HSV segmentation, morphology, connected components, NMS, frame annotation"],
        ["Visualization & Video", "Matplotlib, HTML5 Canvas, FFmpeg", "Geo-located waste map, Gaussian KDE heatmap, interactive dashboard, demo video"],
        ["Operating System & VCS", "Windows 11, Git / GitHub", "Execution environment, version control, and repository hosting"],
    ], col_widths=[4.2 * cm, 5.2 * cm, 7.8 * cm])
    story.append(tools_tbl)

    # 4. System Design & Methodology
    story.append(Paragraph("4. System Design &amp; Methodology", h2))
    story.append(Paragraph(
        "<b>a) 3D Environment Design (worlds/beach_park_survey.wbt):</b> A 60 m x 40 m coastal zone divided into "
        "Ocean Water, Sandy Beach (SandyGround), Wooden Boardwalk with curbs, and Public Park (Grass). Non-litter "
        "objects (palm/oak/pine trees, park benches, public waste bins, lamp posts, beach towels, and umbrellas) "
        "test detector robustness against false positives. An enlarged safety-orange high-visibility canopy and rotor "
        "pods (~1.30 m span) are mounted via Mavic2Pro.bodySlot above the camera plane.<br/>"
        "<b>b) Coverage Path Planning &amp; Flight Control (drone_litter_survey.py):</b> The drone takes off to 7.5 m "
        "altitude (clearing 5.0 m trees) and executes a 5-pass Boustrophedon (lawnmower) grid spaced 6.0 m apart. "
        "With a 640x480 camera (FOV = 1.0 rad), ground swath is 8.20 m (~27% overlap). A turn-then-fly outer loop "
        "prevents yaw/roll cross-coupling during 90-degree turns, feeding an inner-loop PD attitude + cubic altitude controller.<br/>"
        "<b>c) Object Detection (detector.py):</b> Supports hybrid (CV + Recognition GT evaluation), pure CV, YOLO, and "
        "Webots Recognition modes. Raw BGRA frames are converted to HSV, segmented across 5 litter color bands, cleaned "
        "morphologically, filtered by altitude-scaled pixel area and 12 px border-clipping exclusion, and refined with NMS.<br/>"
        "<b>d) 3D Geo-Localization &amp; Mapping (mapper.py):</b> Pinhole camera rays through each detection centroid are "
        "transformed by live gimbal pitch and IMU roll/pitch/yaw onto z = 0.04 m. Detections within 1.25 m across frames "
        "are clustered into single waste pins and exported as waste_map.png, waste_report.html, detections.csv, and detections.json.",
        body,
    ))

    # 5. Live Simulation Results
    story.append(Paragraph("5. Experimental Results (Webots R2025a Simulation)", h2))
    res_tbl = styled_table([
        ["Metric", "Observed Result"],
        ["Total Confirmed Waste Items", f"{summary.get('total_detected_waste', 'N/A')} (Beach: {by_zone.get('beach', 0)}, Park: {by_zone.get('park', 0)})"],
        ["Category Breakdown", f"Bottles: {by_class.get('plastic_bottle',0)}, Cans: {by_class.get('aluminum_can',0)}, Bags: {by_class.get('plastic_bag',0)}, Boxes: {by_class.get('cardboard_box',0)}, Cups: {by_class.get('coffee_cup',0)}"],
        ["Survey Flight Duration / Altitude", f"{summary.get('duration_s', 'N/A')} s at {summary.get('altitude_m', 7.5)} m AGL"],
        ["Precision / Recall / F1 Score", f"{ev.get('precision', 0)*100:.1f}% / {ev.get('recall', 0)*100:.1f}% / {ev.get('f1', 0)*100:.1f}% (Class Accuracy: {ev.get('class_accuracy', 0)*100:.1f}%)"],
        ["Mean 3D Geo-Localization Error", f"{ev.get('mean_loc_error_m', 0):.3f} m"],
    ], col_widths=[6.0 * cm, 11.2 * cm])
    story.append(res_tbl)
    story.append(Spacer(1, 8))

    map_img = os.path.join(OUT_DIR, "waste_map.png")
    if os.path.isfile(map_img):
        story.append(RLImage(map_img, width=16.8 * cm, height=9.2 * cm))
        story.append(Spacer(1, 6))

    # 6. Execution Procedures
    story.append(PageBreak())
    story.append(Paragraph("6. Procedures to Execute the Project", h2))
    proc_tbl = styled_table([
        ["Step", "Procedure"],
        ["1", "Install Cyberbotics Webots R2025a and Python 3.10+ (configure Python path in Webots Preferences -> General)."],
        ["2", "Install Python packages: pip install -r requirements.txt (numpy, scipy, pillow, matplotlib)."],
        ["3", "Open worlds/beach_park_survey.wbt in Webots (internet required on first launch to cache official EXTERNPROTOs)."],
        ["4", "Click Play in Webots. The drone autonomously takes off, flies the 11-waypoint grid, and lands on the helipad."],
        ["5", "Inspect generated outputs in output/: waste_map.png, waste_report.html, detections.csv, detections.json, frames/."],
        ["6", "(Optional) Run offline validation without GUI: python scripts/verify_pipeline.py."],
    ], col_widths=[1.4 * cm, 15.8 * cm])
    story.append(proc_tbl)
    story.append(Spacer(1, 10))

    # 7. Files Overview
    story.append(Paragraph("7. Project Files Inventory", h2))
    files_tbl = styled_table([
        ["File Path", "Description"],
        ["worlds/beach_park_survey.wbt", "Webots R2025a beach & park environment, props, 20 litter objects, Mavic 2 Pro"],
        ["protos/Litter{Bottle,Can,Bag,Box,Cup}.proto", "Custom enlarged 3D litter PROTOs with PBRAppearance & recognitionColors"],
        ["controllers/drone_litter_survey/drone_litter_survey.py", "Autonomous flight PID controller, state machine, gimbal stabilizer"],
        ["controllers/drone_litter_survey/detector.py", "Multi-class CV (HSV + morphology + NMS) & YOLOv8/Recognition detector"],
        ["controllers/drone_litter_survey/mapper.py", "3D ray-ground geo-localization, spatial clustering, PNG/HTML/CSV/JSON export"],
        ["scripts/verify_pipeline.py & build_demo_video.py", "Offline unit/integration verification and <2 min demo video builder"],
        ["README.md & requirements.txt", "Project documentation and Python dependencies"],
    ], col_widths=[7.5 * cm, 9.7 * cm])
    story.append(files_tbl)
    story.append(Spacer(1, 10))

    # 8. Detailed Contribution of Each Member
    story.append(Paragraph("8. Detailed Contribution of Each Team Member", h2))
    contrib_tbl = styled_table([
        ["Team Member (Roll No.)", "Responsibilities & Deliverables"],
        ["Markanda Meher (206126020)",
         "• Designed the coastal beach, boardwalk, and park layout in beach_park_survey.wbt.\n"
         "• Authored the 5 custom Litter*.proto 3D models with PBR materials & recognitionColors.\n"
         "• Built the enlarged high-visibility Mavic2Pro bodySlot survey shell and camera configuration.\n"
         "• Managed project documentation, final integration testing, and GitHub repository setup."],
        ["Nikhil (206126021)",
         "• Implemented Mavic 2 Pro inner-loop PD attitude and cubic altitude PID stabilization.\n"
         "• Designed the 5-pass Boustrophedon (lawnmower) coverage path planner and swath spacing.\n"
         "• Developed turn-then-fly outer-loop guidance and active 3-axis camera gimbal stabilization.\n"
         "• Tuned flight speed, waypoint tolerances, and autonomous helipad landing sequence."],
        ["Vivek Kumar (306426001)",
         "• Built the multi-class HSV + morphological + altitude-scaled CV litter detector and NMS.\n"
         "• Implemented 3D pinhole ray-to-ground projection using live GPS, IMU, and gimbal angles.\n"
         "• Developed online spatial clustering, Webots Recognition accuracy benchmarking, and KDE heatmap.\n"
         "• Created the waste_map.png exporter, interactive waste_report.html dashboard, and offline verifier."],
    ], col_widths=[4.8 * cm, 12.4 * cm])
    story.append(contrib_tbl)

    doc.build(story)
    return pdf_path


def build_viva_pdf() -> str:
    os.makedirs(DOCS_DIR, exist_ok=True)
    pdf_path = os.path.join(DOCS_DIR, "Viva_And_Technical_Guide.pdf")
    doc = SimpleDocTemplate(
        pdf_path, pagesize=A4,
        leftMargin=1.8 * cm, rightMargin=1.8 * cm,
        topMargin=1.6 * cm, bottomMargin=1.6 * cm,
        title="Viva Preparation & Technical Walkthrough",
    )
    styles = getSampleStyleSheet()
    h1 = ParagraphStyle("VH1", parent=styles["Heading1"], fontSize=16.5, textColor=colors.HexColor("#0f172a"), spaceAfter=6)
    h2 = ParagraphStyle("VH2", parent=styles["Heading2"], fontSize=12, textColor=colors.HexColor("#0369a1"), spaceBefore=9, spaceAfter=4)
    body = ParagraphStyle("VBody", parent=styles["Normal"], fontSize=9.4, leading=13.5, textColor=colors.HexColor("#1e293b"))
    qa_q = ParagraphStyle("QAQ", parent=styles["Normal"], fontSize=9.5, leading=13, textColor=colors.HexColor("#0f172a"), fontName="Helvetica-Bold", spaceBefore=5)
    qa_a = ParagraphStyle("QAA", parent=styles["Normal"], fontSize=9.2, leading=13, textColor=colors.HexColor("#334155"), leftIndent=10, spaceAfter=3)

    story = [
        Paragraph("Viva Preparation &amp; Step-by-Step Technical Guide", h1),
        Paragraph("Team: Markanda Meher (206126020), Nikhil (206126021), Vivek Kumar (306426001)", styles["Normal"]),
        Spacer(1, 6),
        Paragraph("1. Step-by-Step Execution Flow", h2),
        Paragraph(
            "<b>Stage 1 — World Initialization:</b> Webots R2025a loads beach_park_survey.wbt (8 ms physics step, ENU world). "
            "The 60x40 m world includes Ocean, Sandy Beach, Boardwalk, Public Park, non-litter distractors (trees, benches, "
            "bins, towels, umbrellas), 20 enlarged litter items, and the Mavic 2 Pro drone on the (-18, -12) helipad.<br/>"
            "<b>Stage 2 — Takeoff &amp; Stabilization:</b> After 0.5 s settle, the drone climbs to 7.5 m using a cubic altitude "
            "controller around hover thrust (68.5) and PD attitude feedback from InertialUnit and Gyro.<br/>"
            "<b>Stage 3 — Coverage Path Planning:</b> Uses a Boustrophedon (lawnmower) pattern with 6.0 m spacing across "
            "y = -11.5 to +12.5. At 7.5 m altitude and 1.0 rad horizontal FOV, the camera swath is 8.20 m (~27% overlap). "
            "Turn-then-fly logic rotates in place when heading error exceeds 18 deg, then cruises forward smoothly.<br/>"
            "<b>Stage 4 — AI / Computer Vision Detection:</b> Camera frames (640x480 BGRA @ 15.6 Hz) are converted to HSV. "
            "Five tuned color bands + morphological opening/closing + altitude-scaled area bounds + 12 px border exclusion "
            "isolate litter while ignoring towels, umbrellas, benches, and ocean. Optional YOLOv8 deep learning is supported.<br/>"
            "<b>Stage 5 — 3D Geo-Localization &amp; Clustering:</b> Pinhole rays through each detection centroid are rotated by "
            "gimbal pitch and drone RPY onto z = 0.04 m. Sightings within 1.25 m are merged into unique pins (>= 3 observations).<br/>"
            "<b>Stage 6 — Landing &amp; Export:</b> After Waypoint 11, the drone descends onto the helipad and exports "
            "waste_map.png (with Gaussian KDE hotspot density), waste_report.html, detections.csv, and detections.json.",
            body,
        ),
        Paragraph("2. Algorithms Summary (AI/ML, Path Planning &amp; Geometry)", h2),
        styled_table([
            ["Module", "Algorithm / Technique Used", "Key Role in Project"],
            ["Coverage Planner", "Boustrophedon (Lawnmower) Grid", "Guarantees 100% area coverage with ~27% swath overlap"],
            ["Motion Guidance", "Turn-then-Fly + Lateral Drift Damping", "Prevents yaw/roll cross-coupling and motor saturation"],
            ["Flight Control", "PD Roll/Pitch/Yaw + Cubic Altitude Control", "Smooth hover and stable downward camera pointing"],
            ["Object Detection", "HSV Segmentation + Morphology + NMS (+YOLOv8)", "Classifies 5 litter types, rejects large distractors"],
            ["Geo-Localization", "Pinhole Ray + ZYX Euler Matrix Intersection", "Maps 2D pixel centroids to 3D ground (X, Y) in meters"],
            ["Deduplication &amp; Map", "Online Nearest-Neighbor Clustering + 2D KDE", "Consolidates ~100 frames/item into 1 pin + heatmap"],
        ], col_widths=[3.4 * cm, 6.2 * cm, 7.6 * cm]),
        PageBreak(),
        Paragraph("3. Key Viva Questions &amp; Answers", h2),
    ]

    qas = [
        ("Q1. Why simulate a drone rather than a ground robot for park/beach litter survey?",
         "A drone traverses sand, grass, curbs, and water edges effortlessly, clears obstacles like benches and trees at 7.5 m altitude, and captures wide-swath nadir images for fast mapping."),
        ("Q2. What coordinate convention does Webots R2025a use?",
         "World coordinates are ENU (+X East, +Y North, +Z Up) and body coordinates are FLU (+X Forward, +Y Left, +Z Up). Altitude is gps.getValues()[2]."),
        ("Q3. How is camera swath width calculated for path planning?",
         "Swath = 2 * altitude * tan(FOV / 2) = 2 * 7.5 * tan(0.5) = 8.20 m. Using 6.0 m spacing gives ~27% overlap so no litter is missed between passes."),
        ("Q4. Why use HSV instead of RGB for color-based object segmentation?",
         "HSV decouples chromatic Hue from lighting intensity (Value), making detections invariant to shadows and sunlit sand versus darker park grass."),
        ("Q5. Why did you add 12 px border-clipping rejection in detector.py?",
         "When large distractors like beach towels or ocean edges enter the camera border, only a small sliver is visible inside the frame. Rejecting border-touching blobs eliminates those false positives."),
        ("Q6. How do you separate orange coffee cups from brown cardboard boxes?",
         "Under Webots PBR linear-to-sRGB gamma correction both share 14-42 deg hue, so they are separated by altitude-scaled physical pixel area (coffee cup <= 380*scale px^2 vs. cardboard box >= 385*scale px^2)."),
        ("Q7. Is Webots CameraRecognition used as the primary detector?",
         "No. In default hybrid mode, all detections and map pins come purely from our computer vision pipeline on raw RGB images; Recognition is only logged separately as ground truth to compute Precision, Recall, F1, and Localization Error."),
        ("Q8. How does 3D pixel-to-ground geo-localization work?",
         "A unit ray through pixel (u, v) using fx = (W/2)/tan(FOV/2) is rotated by the gimbal pitch sensor and drone IMU roll/pitch/yaw into world space, then intersected with the ground plane z = 0.04 m."),
        ("Q9. How do you prevent counting the same bottle 50 times across video frames?",
         "WasteMapper clusters detections within 1.25 m using running centroid averaging and majority class voting, requiring at least 3 frame observations to confirm a pin."),
        ("Q10. How can a deep learning detector like YOLOv8 be plugged in?",
         "LitterDetector includes a 'yolo' backend using ultralytics.YOLO; setting LITTER_DETECTOR_MODE=yolo and YOLO_WEIGHTS=model.pt switches seamlessly without changing mapping or flight code."),
        ("Q11. Why did you enlarge the drone and litter objects visually?",
         "In a 60x40 m outdoor world, a 32 cm Mavic 2 Pro and 12 cm cans look tiny from wide camera viewpoints. Adding a 1.30 m high-vis bodySlot shell (above the camera plane) and ~1.8x larger litter PROTOs makes both clearly identifiable."),
        ("Q12. What safety features exist during flight?",
         "Cruise altitude (7.5 m) clears 5.0 m trees, pressing 'E' triggers early return-to-home landing and export, and an attitude upset guard (|roll| or |pitch| > 1.3 rad) safely halts and saves collected data."),
    ]
    for q, a in qas:
        story.append(Paragraph(q, qa_q))
        story.append(Paragraph(a, qa_a))

    doc.build(story)
    return pdf_path


if __name__ == "__main__":
    summary_data = load_summary()
    p1 = build_submission_pdf(summary_data)
    p2 = build_viva_pdf()
    print(f"Generated: {p1}")
    print(f"Generated: {p2}")
