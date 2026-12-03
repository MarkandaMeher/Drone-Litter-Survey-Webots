# Viva Preparation & Complete Technical Walkthrough

**Project:** Autonomous Drone Litter Survey & Waste Location Mapping (Webots R2025a)  
**Team:** Markanda Meher (`206126020`), Nikhil (`206126021`), Vivek Kumar (`306426001`)

---

## 1. End-to-End Step-by-Step Process

### Step 1: Simulation World & Custom Asset Construction
1. Webots loads `worlds/beach_park_survey.wbt` (`#VRML_SIM R2025a utf8`) with `basicTimeStep = 8 ms` (`125 Hz` physics) and ENU (`East-North-Up`) coordinates.
2. Four terrain zones are constructed across a `60 m × 40 m` coastal region:
   - **Ocean Water** (`y < -15 m`): translucent blue PBR water + shoreline foam & coastal rocks.
   - **Sandy Beach** (`-15 m ≤ y < -0.8 m`): `Floor` with `SandyGround` appearance, beach towels, colorful umbrellas, and palm trees (`SimpleTree`).
   - **Boardwalk** (`-0.8 m ≤ y ≤ 0.8 m`): wooden walkway with side curbs.
   - **Public Park** (`y > 0.8 m`): `Floor` with `Grass` appearance, park benches (`Bench`), public waste bins (`PublicBin`), lamp posts, oak/birch/pine trees (`SimpleTree`), and a helipad at `(-18, -12)`.
3. **20 Enlarged Litter Objects** (across 5 classes: `plastic_bottle`, `aluminum_can`, `plastic_bag`, `cardboard_box`, `coffee_cup`) are instantiated from custom local PROTOs (`protos/Litter*.proto`). Each PROTO defines realistic 3D PBR geometry and a `recognitionColors` field for ground-truth validation.

### Step 2: Autonomous Drone Takeoff & Stabilization
1. The **DJI Mavic 2 Pro** (`Mavic2Pro`) starts on the helipad at `(-18, -12, 0.12)` and settles for `0.5 s`.
2. In `TAKEOFF` state, the vertical controller drives all four propellers around the hover thrust baseline (`K_VERTICAL_THRUST = 68.5`) using a **cubic proportional error function** (`K_VERTICAL_P * clamp(target_alt - z + 0.6, -1, 1)^3`) until reaching cruise altitude (`7.5 m`, well above `5.0 m` trees).
3. Inner-loop PD attitude stabilization keeps `roll ≈ 0` and `pitch ≈ 0` using `InertialUnit` angles and `Gyro` angular rates.

### Step 3: Coverage Path Planning & Turn-Then-Fly Navigation
1. **Why Boustrophedon (Lawnmower) Coverage?**
   - At `7.5 m` altitude with horizontal `FOV = 1.0 rad` (`640×480`), the camera ground swath width is:
     $$W_{\text{swath}} = 2 \cdot h \cdot \tan\left(\frac{\text{FOV}}{2}\right) = 2 \times 7.5 \times \tan(0.5) \approx 8.20\text{ m}$$
   - Survey lines are spaced `6.0 m` apart (`y = -11.5, -5.5, 0.5, 6.5, 12.5`) between `x = -16.5` and `+16.5`, giving `~27%` side-lap coverage so no coastal area is missed.
2. **Turn-Then-Fly Guidance**:
   - Whenever heading error `|yaw_err| > 0.32 rad` (`~18°`), the drone slows forward motion (`desired_v_fwd = 0`) and rotates smoothly in place (`yaw_ref` clamped to `±0.55`).
   - Once aligned, it accelerates smoothly forward (`desired_v_fwd <= 2.6 m/s`, `pitch_ref` clamped to `±2.3`), while `roll_ref` damps lateral drift (`v_left -> 0`). This prevents yaw/roll cross-coupling instability during sharp 90° turns.

### Step 4: Gimbal Control & Computer Vision Object Detection
1. The 3-axis camera gimbal actively tilts downward to `GIMBAL_TARGET_PITCH = 1.48 rad` (`~85°` nadir) while compensating for drone `roll` and `pitch`.
2. Every `64 ms` (`15.625 Hz`), the controller reads the `640×480` BGRA camera buffer (`camera.getImage()`), converts it to RGB, and passes it to `LitterDetector`:
   - **HSV Color-Space Segmentation**: Converts RGB to Hue (`0–360°`), Saturation (`0–1`), Value (`0–1`) so detection stays robust across sunlit sand vs. shaded park grass (accounting for Webots PBR linear-to-sRGB gamma shift on orange/brown hues).
   - **Morphological Filtering**: Binary opening/closing removes sensor noise and merges multi-part objects (e.g., bottle + white label, bag + pink stripe).
   - **Altitude-Scaled Geometric Filtering & Border Rejection**: Connected components are filtered by aspect ratio, fill ratio, and dynamic pixel-area bounds scaled by `(8.0 / altitude_m)^2`. Objects touching the outer `12 px` margin or exceeding `max_litter` area (beach towels, umbrellas, boardwalk, ocean, benches) are rejected.
   - **Cross-Class Non-Maximum Suppression (NMS)** (`IoU < 0.35`) ensures one crisp box per item.
   - **Optional YOLOv8 Backend**: Set `LITTER_DETECTOR_MODE=yolo` and `YOLO_WEIGHTS=best.pt` to swap in a trained CNN/YOLO detector with zero pipeline changes.

### Step 5: 3D Geo-Localization & Spatial Clustering
1. **Pinhole Ray Projection**: For each bounding-box center `(u, v)`, focal length `fx = (W/2)/tan(FOV/2)` constructs a normalized camera ray `d_cam = normalize([1, -(u-cx)/fx, -(v-cy)/fy])`.
2. **Coordinate Transformation**: The ray is rotated by gimbal pitch `R_y(gamma)` and drone attitude `R_wb = R_z(yaw) R_y(pitch) R_x(roll)` into world coordinates `d_world`, and intersected with `z = 0.04 m`:
   $$t = \frac{z_{\text{ground}} - p_{\text{cam},z}}{d_{\text{world},z}}, \quad (X, Y) = (p_{\text{cam},x} + t d_{\text{world},x},\; p_{\text{cam},y} + t d_{\text{world},y})$$
3. **Spatial Deduplication**: Repeated detections across consecutive video frames within `1.25 m` are merged into a single `WasteCluster` using running mean coordinates and majority class voting (requiring `>= 3` observations to reject transient noise).

### Step 6: Return-to-Home, Evaluation & Map Export
1. After Waypoint 11 `(-18, -12)`, the drone enters `LAND`, descends smoothly onto the helipad, and cuts propellers (`DONE`).
2. `WasteMapper` evaluates CV detections against Webots `Recognition` ground truth (in `hybrid` mode) and exports `output/waste_map.png` (with a 2D Gaussian KDE hotspot density overlay), `output/waste_report.html`, `output/detections.csv`, `output/detections.json`, and annotated snapshots in `output/frames/`.

---

## 2. Viva Questions & Model Answers

1. **Q: Why did you use DJI Mavic 2 Pro instead of a ground rover?**  
   **A:** Aerial drones cover large, uneven outdoor areas like sandy beaches, boardwalks, and grassy parks quickly without getting stuck in sand or blocked by benches/curbs, and provide an unobstructed top-down view for wide-area litter mapping.

2. **Q: What coordinate system does Webots R2025a use?**  
   **A:** Webots R2025a uses **ENU (East-North-Up)** for the world (`+X` East, `+Y` North, `+Z` Up) and **FLU (Forward-Left-Up)** for the drone body. Hence `gps.getValues()[2]` is altitude.

3. **Q: How does the altitude controller stabilize the drone?**  
   **A:** It adds a cubic vertical error term `K_VERTICAL_P * clamp(target_alt - z + 0.6, -1, 1)^3` to the hover thrust baseline `K_VERTICAL_THRUST = 68.5`. The `0.6` offset compensates for gravity and steady-state thrust sag.

4. **Q: Why do two propellers spin positive and two spin negative?**  
   **A:** Quadcopters use counter-rotating pairs (front-left & rear-right spin CCW; front-right & rear-left spin CW) so aerodynamic reaction torques cancel out during hover and differential speeds produce controlled yaw torque.

5. **Q: What path planning algorithm is used and why?**  
   **A:** **Boustrophedon (lawnmower) coverage path planning**. Unlike point-to-point shortest-path algorithms (A*, Dijkstra), a survey mission requires 100% area coverage. With `8.2 m` camera swath at `7.5 m` altitude, `6.0 m` pass spacing guarantees `~27%` overlap across the `60×40 m` site.

6. **Q: Why did you implement "turn-then-fly" instead of turning and strafing simultaneously?**  
   **A:** Simultaneous sharp 90° yaw commands, hard pitch braking, and lateral roll disturbances create strong cross-coupling and motor saturation (`maxVelocity = 576`). Slowing forward speed when `|yaw_err| > 18°` keeps attitude angles small (`< 5°`) and camera frames blur-free.

7. **Q: Why use HSV color space instead of RGB for classical CV litter detection?**  
   **A:** In RGB, brightness/shadows change all three channels proportionally. HSV separates **Hue** (true color) from **Saturation** and **Value** (lighting intensity), making detection reliable across bright sunlit beach sand and shaded grass.

8. **Q: How do you avoid false positives from large red/blue beach towels, umbrellas, or ocean water?**  
   **A:** Two mechanisms: (1) **Altitude-scaled area thresholds** reject any blob larger than `max_litter` (`3800 * (8/alt)^2 px²`), and (2) **Border clipping rejection** drops detections touching the outer `12 px` edge so partially visible large objects (towels/ocean entering frame) never masquerade as small litter.

9. **Q: How are `coffee_cup` (orange) and `cardboard_box` (brown) separated if their hues overlap?**  
   **A:** Under Webots PBR linear-to-sRGB gamma correction, both fall near `14°–42°` hue, so we split them cleanly by **physical/pixel area** (`coffee_cup <= 380*scale px²` vs. `cardboard_box >= 385*scale px²`) plus saturation/value bounds.

10. **Q: Could a deep learning model like YOLOv8 be used instead?**  
    **A:** Yes—`LitterDetector` already includes a built-in `'yolo'` mode (`ultralytics.YOLO`) that accepts a `.pt` weights path via `LITTER_DETECTOR_MODE=yolo` and `YOLO_WEIGHTS`.

11. **Q: Is Webots `CameraRecognition` used to cheat during detection?**  
    **A:** No. In default `'hybrid'` mode, **all bounding boxes and map coordinates come strictly from the `'cv'` image detector** on raw RGB pixels. Webots `Recognition` is only logged separately as ground truth to compute Precision, Recall, F1, and Localization Error.

12. **Q: How do you convert a 2D pixel `(u, v)` into a 3D world coordinate `(X, Y)`?**  
    **A:** Using pinhole intrinsics (`fx = (W/2)/tan(FOV/2)`), we build a camera-frame unit ray, rotate it by the live gimbal pitch (`camera pitch sensor`) and drone 3D attitude (`R_z(yaw)R_y(pitch)R_x(roll)`), and intersect the ray with the ground plane `z = 0.04 m`.

13. **Q: Why does a single bottle appear in ~50 consecutive frames, and how do you avoid counting it 50 times?**  
    **A:** At `15.6 Hz` camera rate and `~1.5 m/s` speed, each item stays in view for `~4 seconds`. `WasteMapper` performs **online spatial clustering**: detections within `1.25 m` are merged into one cluster using running centroid averaging and majority class voting, requiring `>= 3` observations to confirm.

14. **Q: How is the waste density heatmap generated?**  
    **A:** Using a **2D Gaussian Kernel Density Estimate (KDE)** (`sigma = 2.6 m`) summed over all confirmed waste coordinates and rendered as `YlOrRd` filled contours with a calibrated colorbar.

15. **Q: What happens if the drone encounters an unexpected tilt or the user wants to stop early?**  
    **A:** Pressing `E` in Webots commands an immediate return-to-home landing and export. Additionally, an attitude safety guard (`|roll| > 1.3` or `|pitch| > 1.3`) halts flight and exports all data collected so far.

16. **Q: Why is the drone flying at `7.5 m` altitude?**  
    **A:** Trees in the park are up to `5.0 m` tall and lamp posts are `3.5 m` tall, so `7.5 m` provides a `2.5 m` vertical safety clearance while keeping `~1.25 cm/pixel` ground resolution so small cans and cups remain `15–20 px` wide.
