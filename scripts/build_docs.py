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
    styles = getSampleStyleSheet()
    hdr_style = ParagraphStyle(
        "TblHdr", parent=styles["Normal"], fontName="Helvetica-Bold",
        fontSize=9.2, leading=11.5, textColor=colors.white,
    )
    cell_style = ParagraphStyle(
        "TblCell", parent=styles["Normal"], fontName="Helvetica",
        fontSize=8.8, leading=11.8, textColor=colors.HexColor("#1e293b"),
    )
    wrapped = []
    for r_idx, row in enumerate(data):
        st = hdr_style if r_idx == 0 else cell_style
        wrapped.append([
            Paragraph(str(cell).replace("&", "&amp;").replace("\n", "<br/>"), st)
            if not isinstance(cell, Paragraph) else cell
            for cell in row
        ])
    t = Table(wrapped, colWidths=col_widths, repeatRows=1)
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor(header_bg)),
        ("ALIGN", (0, 0), (-1, -1), "LEFT"),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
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
    story.append(Paragraph("Drone Litter Survey and Waste Mapping", h1))
    story.append(Paragraph("Project Submission Report (Webots Simulation)", sub))

    # 1. Team Details & Project Info
    story.append(Paragraph("1. Team Details", h2))
    meta_tbl = styled_table([
        ["Field", "Details"],
        ["Question No.", "11"],
        ["Project Title", "Simulate a drone surveying a public park or beach. Use object detection to identify litter in camera images and create a map of detected waste locations."],
        ["Environment / Platform", "Webots R2025a Simulator, Python 3.14, Windows 11"],
    ], col_widths=[4.4 * cm, 12.8 * cm])
    story.append(meta_tbl)
    story.append(Spacer(1, 8))

    team_tbl = styled_table([
        ["Member", "Name", "Roll No."],
        ["Member 1", "Markanda Meher", "206126020"],
        ["Member 2", "Nikhil", "206126021"],
        ["Member 3", "Vivek Kumar", "306426001"],
    ], col_widths=[4.0 * cm, 7.2 * cm, 6.0 * cm], header_bg="#0369a1")
    story.append(team_tbl)

    # 2. Problem Statement
    story.append(Paragraph("2. Problem Statement", h2))
    story.append(Paragraph(
        "Public parks and beaches often have scattered waste such as plastic bottles, drink cans, "
        "plastic bags, cardboard boxes, and coffee cups. Checking large outdoor areas manually takes time. "
        "This project simulates a drone in Webots that flies over a park and beach, uses camera-based "
        "object detection to spot litter on the ground, estimates each item's position, and saves a map "
        "of all detected waste locations.",
        body,
    ))

    # 3. Tools Used & Environment
    story.append(Paragraph("3. Tools Used &amp; Environment", h2))
    tools_tbl = styled_table([
        ["Item", "Tool / Library", "Use in Project"],
        ["Simulator", "Webots R2025a", "3D park/beach world, physics, and drone sensors"],
        ["Drone Model", "DJI Mavic 2 Pro (Mavic2Pro PROTO)", "Quadcopter with GPS, IMU, gyro, and camera"],
        ["Programming Language", "Python 3.14", "Drone flight controller and image processing scripts"],
        ["Python Libraries", "NumPy, SciPy, Pillow, Matplotlib", "Image masks, clustering, and saving the waste map"],
        ["Optional Backends", "OpenCV / YOLOv8 (supported)", "Alternative object detection backends if installed"],
        ["Platform", "Windows 11, Git / GitHub", "Running the simulation and storing project files"],
    ], col_widths=[4.2 * cm, 5.8 * cm, 7.2 * cm])
    story.append(tools_tbl)

    # 4. Project Design
    story.append(Paragraph("4. Design", h2))
    story.append(Paragraph(
        "<b>1) Simulation World (worlds/beach_park_survey.wbt):</b> A 60 m x 40 m area with ocean water, "
        "sandy beach, a wooden boardwalk, and park grass. It contains trees, benches, waste bins, lamp posts, "
        "beach towels, umbrellas, and 20 litter items created using 5 PROTO files in protos/ "
        "(LitterBottle, LitterCan, LitterBag, LitterBox, LitterCup). The Mavic 2 Pro drone starts on a "
        "helipad at (-18, -12) with an orange/yellow top frame so it is easy to see.<br/>"
        "<b>2) Drone Flight Controller (drone_litter_survey.py):</b> The drone takes off to 7.5 m height, "
        "tilts its camera downward, follows 11 waypoints in a simple back-and-forth (lawnmower) pattern over "
        "the beach and park, and returns to land on the helipad.<br/>"
        "<b>3) Object Detection (detector.py):</b> Reads 640x480 camera frames and detects the 5 litter types "
        "using HSV color ranges, pixel area limits, and basic border filtering so large objects like towels, "
        "benches, and the ocean are ignored. Webots Recognition can also be used to check accuracy.<br/>"
        "<b>4) Waste Location Mapping (mapper.py):</b> Converts each detected object's pixel center to a "
        "ground (X, Y) coordinate using the drone's GPS, orientation, and camera tilt. Nearby detections across "
        "frames are grouped into one point so items are not counted twice, and the final map and tables are saved.",
        body,
    ))

    # 5. Simulation Output
    story.append(Paragraph("5. Simulation Output", h2))
    res_tbl = styled_table([
        ["Item", "Result from Webots Run"],
        ["Detected Waste Items", f"{summary.get('total_detected_waste', 'N/A')} (Beach: {by_zone.get('beach', 0)}, Park: {by_zone.get('park', 0)})"],
        ["Count by Type", f"Bottles: {by_class.get('plastic_bottle',0)}, Cans: {by_class.get('aluminum_can',0)}, Bags: {by_class.get('plastic_bag',0)}, Boxes: {by_class.get('cardboard_box',0)}, Cups: {by_class.get('coffee_cup',0)}"],
        ["Flight Time & Height", f"{summary.get('duration_s', 'N/A')} s at {summary.get('altitude_m', 7.5)} m height"],
        ["Match with World Objects", f"Precision: {ev.get('precision', 0)*100:.1f}%, Recall: {ev.get('recall', 0)*100:.1f}%, Mean Position Error: {ev.get('mean_loc_error_m', 0):.3f} m"],
    ], col_widths=[5.5 * cm, 11.7 * cm])
    story.append(res_tbl)
    story.append(Spacer(1, 8))

    map_img = os.path.join(OUT_DIR, "waste_map.png")
    if os.path.isfile(map_img):
        story.append(RLImage(map_img, width=16.8 * cm, height=9.2 * cm))
        story.append(Spacer(1, 6))

    # 6. Execution Procedures
    story.append(PageBreak())
    story.append(Paragraph("6. Procedures to Run the Project", h2))
    proc_tbl = styled_table([
        ["Step", "Action"],
        ["1", "Install Webots R2025a and Python 3, then run: pip install -r requirements.txt."],
        ["2", "Set your Python executable path in Webots under Tools -> Preferences -> General."],
        ["3", "Open worlds/beach_park_survey.wbt in Webots and click the Play button."],
        ["4", "Wait for the drone to finish the 11-waypoint flight and land on the helipad (or press 'E' to land early)."],
        ["5", "Open the output/ folder to view waste_map.png, waste_report.html, detections.csv, detections.json, demo_video.mp4, and frames/."],
    ], col_widths=[1.4 * cm, 15.8 * cm])
    story.append(proc_tbl)
    story.append(Spacer(1, 10))

    # 7. Files Overview
    story.append(Paragraph("7. Project Files", h2))
    files_tbl = styled_table([
        ["File / Folder", "Purpose"],
        ["worlds/beach_park_survey.wbt", "Webots beach and park world file"],
        ["protos/Litter{Bottle,Can,Bag,Box,Cup}.proto", "3D models for the 5 waste item types"],
        ["controllers/drone_litter_survey/drone_litter_survey.py", "Main Webots controller for takeoff, waypoints, and landing"],
        ["controllers/drone_litter_survey/detector.py", "Camera image litter detector"],
        ["controllers/drone_litter_survey/mapper.py", "Ground coordinate mapping, grouping, and file export"],
        ["scripts/verify_pipeline.py, build_demo_video.py, build_docs.py", "Offline check, demo video script, and PDF generator"],
        ["README.md & requirements.txt", "Setup instructions and required Python packages"],
    ], col_widths=[7.8 * cm, 9.4 * cm])
    story.append(files_tbl)
    story.append(Spacer(1, 10))

    # 8. Contribution of Team Members
    story.append(Paragraph("8. Contribution of Team Members", h2))
    contrib_tbl = styled_table([
        ["Member (Roll No.)", "Contribution"],
        ["Markanda Meher (206126020)",
         "Implemented the drone flight controller, camera litter detection script, and waste location mapping outputs."],
        ["Nikhil (206126021)",
         "Designed the Webots beach and park world, custom litter models, drone visibility frame, and project documentation."],
        ["Vivek Kumar (306426001)",
         "Helped in initial project planning, and understanding the softwares used."],
    ], col_widths=[5.0 * cm, 12.2 * cm])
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
