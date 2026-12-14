# Pan–Tilt Visual Tracking System | V1.0

**Mark Aizenman · Electrical Engineering project · December 2026**

A two-axis, webcam-based prototype that automatically centers a red object in the camera image. The project combines computer vision, discrete-time proportional feedback, serial communication, servo actuation, custom 3D-printed mechanics, and experimental validation.

## Prototype and demonstration

![Assembled pan-tilt tracking prototype](media/prototype.jpg)

[![Watch the demonstration video](media/demo_cover.jpg)](media/demo.mp4)

[Watch or download the MP4 demonstration](media/demo.mp4) · [Front view of the assembled prototype](media/prototype_front.jpg)

The demonstration uses original recordings of the working prototype, edited into a short silent montage with English captions. The experimental CSVs are separate from this demonstration.

## System architecture

```mermaid
flowchart LR
    T[Red target] --> C[USB webcam]
    C --> V[Python / OpenCV: HSV mask and target centroid]
    V --> E[Image-center error]
    E --> P[Incremental proportional control + deadband + limits]
    P -->|USB serial 115200 baud| A[Arduino UNO]
    A -->|D9| X[PAN servo]
    A -->|D10| Y[TILT servo]
    X --> M[Printed pan-tilt mechanism]
    Y --> M
    M -->|Camera orientation| C
    V --> L[CSV logger]
    P --> L
    L --> Q[Offline performance analysis]
```

## Hardware and mechanical design

| Component | Function |
| --- | --- |
| USB webcam | Image acquisition |
| Arduino UNO | Serial receiver and servo command generation |
| Two MG90S positional servos | Pan and tilt axes |
| External 5 V / 2 A supply | Servo power |
| Custom 3D-printed base, fork, camera platform and horn | Mechanical integration |
| PC | OpenCV processing, control and data logging |

The stationary base fixes the lower horn while the inverted lower servo rotates the tower. The upper servo drives the camera platform, supported on the opposite side by a passive pivot. Mechanical revisions included cable access, a flat camera platform, stepped screw holes, and low-profile horn variants to accommodate short fasteners and spline fit.

Wiring: PAN signal → D9; TILT signal → D10. Both servos receive power from the external regulated 5 V supply. Connect its ground to Arduino GND and keep the external positive rail separate from the USB-powered Arduino. Center both axes before attaching the horns; disconnect power before mechanical adjustment and stop immediately if the mechanism binds.

## Control and communication

The host detects the red object using HSV segmentation and estimates its centroid. The pixel errors are the centroid coordinates minus the image center. The nominal command update adds or subtracts `Kp × error` to the previous angle on each axis when the corresponding error is outside the deadband. In the supplied final source, PAN subtracts `Kp × error_x` and TILT adds `Kp × error_y`, matching the final mechanical orientation. A lost target leaves the previous commands unchanged. The Arduino firmware bounds both received commands to the configured travel ranges. In the original Python implementation, TILT is clamped after serial transmission; the firmware clamp therefore remains important. This is incremental proportional control using image feedback, not a measured servo-angle PID controller.

| Parameter | V1.0 configuration |
| --- | --- |
| Kp | 0.015 (confirmed in every test log) |
| Deadband | ±40 px per axis (supplied source) |
| Serial baud rate | 115200 |
| Nominal serial send interval | 50 ms |
| PAN limits | 20–160° |
| TILT limits | 40–140° |
| Initial commands | 90°, 90° |
| Serial message | `pan,tilt\n` (integer commands) |
| Centroid smoothing | Exponential smoothing, alpha = 0.3 |
| Minimum contour area | Strictly greater than 500 px² |
| Maximum accepted centroid jump | 120 px |
| Tracking state reset | 15 consecutive missed frames |
| Default HSV red ranges | H: 0–12 or 170–179; S: 170–255; V: 80–255 |

The first acquisition chooses the largest valid contour; subsequent frames choose the nearest contour to the previous centroid. Morphological opening and closing use a 5 × 5 kernel. After a state reset, the detector again selects the largest valid contour. HSV trackbars allow runtime adjustments; their actual settings were not recorded in the CSVs.

## Experimental validation

Five test types, six recorded trials. The raw CSVs are retained unchanged. For comparison, the table below uses the entire recording for each trial, including startup, loss and test transitions. Errors are evaluated only on detected frames. All metrics were recomputed from the supplied CSV files.

| Test | Duration (s) | Frames | Detection (%) | Mean radial error (px) | RMS radial error (px) | FPS |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Static | 48.47 | 1454 | 74.21 | 24.11 | 26.07 | 29.98 |
| Step V1 | 25.27 | 758 | 69.00 | 46.23 | 63.73 | 29.96 |
| Step V2 | 50.79 | 1524 | 86.61 | 53.32 | 71.23 | 29.99 |
| Dynamic | 97.04 | 2912 | 71.88 | 47.92 | 54.92 | 30.00 |
| Reacquisition | 52.28 | 1569 | 61.19 | 23.51 | 33.14 | 29.99 |
| Endurance | 474.29 | 14158 | 90.82 | 70.22 | 85.99 | 29.85 |

![Detection summary](results/detection_summary.png)

### Selected results

- **Static:** A fixed post-settling window of logged time 12–42 s has 90.66% detection, 22.13 px RMS radial error, and 34.23 px maximum radial error. Commands remain at PAN 78.21°, TILT 90°. The entire recording includes initial and final target movements; use the stated interval for steady-state reporting.
- **Step response:** V2 detection rises by 17.62 percentage points (unrounded rates), while detected-frame RMS error rises from 63.73 to 71.23 px. The trials involve manually moved targets, unequal durations and a reported change in distance; this is not a controlled causal comparison. No independently timestamped step inputs are available, so precise settling time is not claimed.
- **Dynamic:** Detection is 71.88% over the entire recording and 81.19% from first to last detection. The commanded PAN and TILT reached a configured limit at least once.
- **Reacquisition:** Five internal losses of at least 2 s ended with detection. The first detected frame was already inside the per-axis deadband in four events; the remaining event reached it after 0.273 s. The five loss durations include intentional occlusion. Time from uncovering to detection cannot be measured without an independent uncovering timestamp.
- **Endurance:** 14,158 frames over 7 min 54 s, with 90.82% detection and a maximum logged inter-frame gap of 108.14 ms. The originally planned ten-minute duration was not reached. Logs cannot establish servo temperature or mechanical wear.

![Dynamic tracking trace](results/dynamic_tracking_test.png)

### Metric definitions and limitations

- Radial pixel error: `sqrt(error_x^2 + error_y^2)` on detected frames only; missing-frame zero placeholders are excluded. RMS is the square root of the mean squared radial error.
- Detection rate: detected frames / all recorded frames in the stated analysis interval.
- FPS: `(N - 1) / (last timestamp - first timestamp)`. Logged FPS fields are not averaged for this metric.
- The 40 px deadband is per coordinate, not a radial threshold. The plotted angles are software commands, not independently measured actual angles.
- Target motion was manual. Distance, ground-truth centroid, external timing markers and temperature were not recorded in these CSVs. Detection fraction is not classification accuracy, and frame rate is not end-to-end control latency.

## Repository contents

- `media/` — original prototype photographs and edited demonstration video
- `data/` — original six CSV recordings
- `results/` — recomputed metric tables and plots
- `analysis/analyze_tests.m` — MATLAB analysis script (provided for local execution; MATLAB execution has not been verified here)
- `cad/` — selected final-generation print models plus original CAD archives and alternative horn fits; printable release includes `cad/horns_double_5p1.stl`, a two-horn STL using the largest user-confirmed horn size (5.1 mm fit)
- `firmware/pan_tilt/pan_tilt.ino` and `software/camera_check.py` — original user-supplied V1.0 source files
- `software/requirements.txt` — Python dependency names
- `firmware/README.md` and `software/README.md` — detailed setup instructions

## Reproducing the prototype

1. Assemble the printed mechanism and wire the servos as described above.
2. Upload `firmware/pan_tilt/pan_tilt.ino` with Arduino IDE (Arduino UNO; Servo library).
3. Install Python dependencies from the repository root: `python -m pip install -r software/requirements.txt`.
4. Verify camera index and serial port in a local copy of `software/camera_check.py` (defaults: camera 1, COM5). Change `log_filename` to a unique filename to avoid overwriting a log. Close Serial Monitor, then run `python software/camera_check.py`. Adjust HSV sliders if needed. Press `q` to stop. See [software setup](software/README.md).
5. Run `analysis/analyze_tests.m` in MATLAB to regenerate analysis from the original test logs.

### Known implementation limitations and future work

- The original tested-source snapshot is retained byte-for-byte. `MAX_SERVO_STEP` and `STEP` are declared but unused: there is no explicit per-update angle-step limiter. The host updates angle commands per detected frame, while serial sending is rate-limited separately.
- Python clamps TILT after constructing/sending the command; firmware clamps the received value before servo actuation. A future revision should clamp both axes before serialization.
- A large centroid jump can be rejected for up to the tracking-reset interval; this may contribute to detection losses during step movements. HSV segmentation may also lose a target under changing lighting or apparent size. The logs do not independently establish the cause.
- The original script uses a fixed log filename and overwrites it in the working directory. Use unique filenames and keep raw data separate. Exact Python package versions and per-run HSV slider settings were not recorded.
- Python syntax was checked during packaging. Hardware execution, Arduino compilation and MATLAB execution were not independently repeated. The original files were supplied by the user as the final version; their identity with every individual trial cannot be independently verified.
- The user confirmed that the largest trial horn (5.1 mm fit) fits the servos. Final assembly photographs and a demonstration video are included in `media/`.
