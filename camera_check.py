import cv2
import numpy as np
import csv
import time
import os
import serial

# --------------------------------------------------
# Functions
# --------------------------------------------------

def nothing(x):
    pass


def contour_center(contour):
    """Return centroid of contour or None if it cannot be calculated."""
    moments = cv2.moments(contour)

    if moments["m00"] == 0:
        return None

    x = int(moments["m10"] / moments["m00"])
    y = int(moments["m01"] / moments["m00"])

    return x, y


# --------------------------------------------------
# Camera
# --------------------------------------------------

CAMERA_ID = 1
camera = cv2.VideoCapture(CAMERA_ID)

if not camera.isOpened():
    raise RuntimeError("Camera could not be opened")


# --------------------------------------------------
# CSV logging
# --------------------------------------------------

start_time = time.time()

KP=0.015
DEADBAND = 40
MAX_SERVO_STEP = 1.0

log_filename = "step_response_test_v2.csv"

log_file = open(log_filename, "w", newline="")
print("CSV path:", os.path.abspath(log_filename))

writer = csv.writer(log_file)

writer.writerow([
    "time",
    "target_x",
    "target_y",
    "error_x",
    "error_y",
    "pan_angle",
    "tilt_angle",
    "target_detected",
    "fps",
    "kp"
])


# --------------------------------------------------
# HSV controls
# --------------------------------------------------

cv2.namedWindow("HSV Controls")

cv2.createTrackbar("H Min", "HSV Controls", 0, 179, nothing)
cv2.createTrackbar("H Max", "HSV Controls", 12, 179, nothing)

cv2.createTrackbar("S Min", "HSV Controls", 170, 255, nothing)
cv2.createTrackbar("S Max", "HSV Controls", 255, 255, nothing)

cv2.createTrackbar("V Min", "HSV Controls", 80, 255, nothing)
cv2.createTrackbar("V Max", "HSV Controls", 255, 255, nothing)


# --------------------------------------------------
# Tracking parameters
# --------------------------------------------------

MIN_AREA = 500

previous_target = None

MAX_JUMP = 120

missed_frames = 0
MAX_MISSED_FRAMES = 15

smooth_target = None
ALPHA = 0.3


# --------------------------------------------------
# Simulated PAN / TILT controller
# --------------------------------------------------

pan_angle = 90
tilt_angle = 90

PAN_MIN = 20
PAN_MAX = 160

TILT_MIN = 40
TILT_MAX = 140


STEP = 2


# --------------------------------------------------
# Morphology
# --------------------------------------------------

kernel = np.ones((5, 5), np.uint8)


# --------------------------------------------------
# FPS
# --------------------------------------------------

previous_frame_time = time.time()


# --------------------------------------------------
# Main loop
# --------------------------------------------------

arduino = serial.Serial("COM5", 115200, timeout=0)
time.sleep(2)

last_sent_pan = None
last_sent_tilt = None
SEND_INTERVAL = 0.05   # 20 Hz
last_send_time = 0

try:

    while True:

        # ------------------------------------------
        # Read camera
        # ------------------------------------------

        success, frame = camera.read()

        if not success:
            print("Failed to read from camera")
            break


        # ------------------------------------------
        # FPS
        # ------------------------------------------

        current_frame_time = time.time()

        delta_time = current_frame_time - previous_frame_time

        if delta_time > 0:
            fps = 1 / delta_time
        else:
            fps = 0

        previous_frame_time = current_frame_time


        # ------------------------------------------
        # Default values for this frame
        # ------------------------------------------

        target_detected = False

        target_x = -1
        target_y = -1

        error_x = 0
        error_y = 0


        # ------------------------------------------
        # Frame center
        # ------------------------------------------

        height, width = frame.shape[:2]

        center_x = width // 2
        center_y = height // 2


        # ------------------------------------------
        # Convert BGR -> HSV
        # ------------------------------------------

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)


        # ------------------------------------------
        # Read HSV sliders
        # ------------------------------------------

        h_min = cv2.getTrackbarPos("H Min", "HSV Controls")
        h_max = cv2.getTrackbarPos("H Max", "HSV Controls")

        s_min = cv2.getTrackbarPos("S Min", "HSV Controls")
        s_max = cv2.getTrackbarPos("S Max", "HSV Controls")

        v_min = cv2.getTrackbarPos("V Min", "HSV Controls")
        v_max = cv2.getTrackbarPos("V Max", "HSV Controls")


        # ------------------------------------------
        # Red range #1
        # ------------------------------------------

        lower_red1 = np.array([h_min, s_min, v_min])
        upper_red1 = np.array([h_max, s_max, v_max])

        mask1 = cv2.inRange(
            hsv,
            lower_red1,
            upper_red1
        )


        # ------------------------------------------
        # Red range #2
        # ------------------------------------------

        lower_red2 = np.array([170, s_min, v_min])
        upper_red2 = np.array([179, s_max, v_max])

        mask2 = cv2.inRange(
            hsv,
            lower_red2,
            upper_red2
        )


        # ------------------------------------------
        # Combine masks
        # ------------------------------------------

        mask = mask1 | mask2


        # ------------------------------------------
        # Remove noise
        # ------------------------------------------

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )


        # ------------------------------------------
        # Find contours
        # ------------------------------------------

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )


        # ------------------------------------------
        # Ignore tiny contours
        # ------------------------------------------

        valid_contours = [
            contour
            for contour in contours
            if cv2.contourArea(contour) > MIN_AREA
        ]


        # ------------------------------------------
        # Select target
        # ------------------------------------------

        if valid_contours:

            if previous_target is None:

                # First acquisition:
                # choose largest valid object
                selected_contour = max(
                    valid_contours,
                    key=cv2.contourArea
                )

            else:

                previous_x, previous_y = previous_target

                # Track object closest to previous position
                selected_contour = min(
                    valid_contours,
                    key=lambda contour:
                    (
                        contour_center(contour)[0] - previous_x
                    ) ** 2
                    +
                    (
                        contour_center(contour)[1] - previous_y
                    ) ** 2
                )


            # --------------------------------------
            # Calculate target center
            # --------------------------------------

            center = contour_center(selected_contour)

            if center is not None:

                candidate_x, candidate_y = center

                valid_target = True


                # ----------------------------------
                # Check maximum jump distance
                # ----------------------------------

                if previous_target is not None:

                    previous_x, previous_y = previous_target

                    distance_squared = (
                        (candidate_x - previous_x) ** 2
                        +
                        (candidate_y - previous_y) ** 2
                    )

                    if distance_squared > MAX_JUMP ** 2:
                        valid_target = False


                # ----------------------------------
                # Valid target
                # ----------------------------------

                if valid_target:

                    target_detected = True
                    missed_frames = 0

                    target_x = candidate_x
                    target_y = candidate_y


                    # ------------------------------
                    # Smooth target position
                    # ------------------------------

                    if smooth_target is None:

                        smooth_x = target_x
                        smooth_y = target_y

                    else:

                        smooth_x = int(
                            ALPHA * target_x
                            +
                            (1 - ALPHA) * smooth_target[0]
                        )

                        smooth_y = int(
                            ALPHA * target_y
                            +
                            (1 - ALPHA) * smooth_target[1]
                        )


                    smooth_target = (
                        smooth_x,
                        smooth_y
                    )

                    previous_target = (
                        target_x,
                        target_y
                    )


                    # ------------------------------
                    # Tracking error
                    # ------------------------------

                    error_x = smooth_x - center_x
                    error_y = smooth_y - center_y


                    # ------------------------------
                    # PAN controller
                    # ------------------------------

                    if abs(error_x) > DEADBAND:
                        pan_angle -= KP * error_x

                    if abs(error_y) > DEADBAND:
                        tilt_angle += KP * error_y

                    # ------------------------------
                    # Mechanical limits
                    # ------------------------------

                    pan_angle = max(PAN_MIN, min(PAN_MAX, pan_angle))

                    pan_cmd = int(round(pan_angle))
                    tilt_cmd = int(round(tilt_angle))

                    now = time.time()

                    if now - last_send_time >= SEND_INTERVAL:
                        arduino.write(
                            f"{pan_cmd},{tilt_cmd}\n".encode()
                        )

                        last_send_time = now

                    tilt_angle = max(TILT_MIN, min(TILT_MAX, tilt_angle))

                    # ------------------------------
                    # Draw target
                    # ------------------------------

                    x, y, w, h = cv2.boundingRect(
                        selected_contour
                    )

                    cv2.rectangle(
                        frame,
                        (x, y),
                        (x + w, y + h),
                        (0, 255, 0),
                        2
                    )

                    cv2.circle(
                        frame,
                        (smooth_x, smooth_y),
                        6,
                        (255, 0, 0),
                        -1
                    )

                    cv2.line(
                        frame,
                        (center_x, center_y),
                        (smooth_x, smooth_y),
                        (0, 255, 255),
                        2
                    )


                    print(
                        "Error X:", error_x,
                        "Error Y:", error_y,
                        "| PAN:", pan_angle,
                        "TILT:", tilt_angle
                    )


        # ------------------------------------------
        # Target lost handling
        # ------------------------------------------

        if not target_detected:

            missed_frames += 1

            if missed_frames >= MAX_MISSED_FRAMES:

                previous_target = None
                smooth_target = None

                print("TARGET LOST")


        # ------------------------------------------
        # CSV logging - EVERY frame
        # ------------------------------------------

        current_time = time.time() - start_time

        writer.writerow([
            current_time,
            target_x,
            target_y,
            error_x,
            error_y,
            pan_angle,
            tilt_angle,
            target_detected,
            fps,
            KP
        ])


        # ------------------------------------------
        # Draw camera center
        # ------------------------------------------

        cv2.circle(
            frame,
            (center_x, center_y),
            6,
            (0, 0, 255),
            -1
        )


        # ------------------------------------------
        # Status text
        # ------------------------------------------

        if target_detected:

            if abs(error_x) <= DEADBAND and abs(error_y) <= DEADBAND:
                system_state = "CENTERED"
                text_color = (0, 255, 0)

            else:
                system_state = "TRACKING"
                text_color = (0, 255, 255)

        else:
            system_state = "TARGET LOST"
            text_color = (0, 0, 255)

        cv2.putText(
            frame,
            f"{system_state} | PAN {pan_angle} | TILT {tilt_angle}",
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            text_color,
            2
        )


        # ------------------------------------------
        # Display
        # ------------------------------------------

        cv2.imshow(
            "USB Camera",
            frame
        )

        cv2.imshow(
            "Red Mask",
            mask
        )


        # ------------------------------------------
        # Quit
        # ------------------------------------------

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break


# --------------------------------------------------
# Cleanup
# --------------------------------------------------

finally:

    log_file.close()
    camera.release()
    cv2.destroyAllWindows()
    arduino.close()