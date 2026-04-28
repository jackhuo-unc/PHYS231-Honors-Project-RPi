#!/usr/bin/env python3

import cv2
import numpy as np
import RPi.GPIO as GPIO
import time
from picamera2 import Picamera2

# --- Camera / detection ---
FRAME_W, FRAME_H = 640, 480
HSV_LOWER = np.array([0, 120, 100])
HSV_UPPER = np.array([15, 255, 255])
MIN_AREA = 500

# --- Stepper motor (NEMA 17 + A4988) ---
STEP_PIN = 20
DIR_PIN  = 21

# Motor mechanics
STEPS_PER_REV = 200          # NEMA 17 standard, full-step mode
DEG_PER_STEP  = 360.0 / STEPS_PER_REV   # 1.8 degrees per step

# Step pulse timing
STEP_PULSE_WIDTH = 0.001     # 1ms HIGH, 1ms LOW = 500Hz max step rate
                             # Plenty fast for tracking, gentle on motor

# Software-tracked position
STEPPER_MIN_DEG = -90.0
STEPPER_MAX_DEG = 90.0
STEPPER_START   = 0.0

# Direction convention - flip if motor turns the wrong way
DIR_POSITIVE = GPIO.LOW     # which logic level makes angle increase
DIR_NEGATIVE = GPIO.HIGH

# --- Control ---
KP = 0.05                    # degrees per pixel of error
DEADBAND_PX = 20             # ignore errors smaller than this
MAX_STEP_DEG = 5.0           # max angle change per control update
                             # (was 1.0 for servo - stepper can handle more now)
MANUAL_STEP_DEG = 5.0        # degrees per keypress in manual mode

# --- Setup ---
GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
GPIO.setup(STEP_PIN, GPIO.OUT, initial=GPIO.LOW)
GPIO.setup(DIR_PIN,  GPIO.OUT, initial=GPIO.LOW)

current_angle = STEPPER_START


def step_pulse():
    """One step pulse: HIGH then LOW."""
    GPIO.output(STEP_PIN, GPIO.HIGH)
    time.sleep(STEP_PULSE_WIDTH)
    GPIO.output(STEP_PIN, GPIO.LOW)
    time.sleep(STEP_PULSE_WIDTH)


def move_stepper(target_angle):
    """
    Move stepper to target_angle (in degrees).
    Computes how many steps are needed and pulses STEP that many times.
    """
    global current_angle

    target_angle = max(STEPPER_MIN_DEG, min(STEPPER_MAX_DEG, target_angle))
    delta_deg = target_angle - current_angle

    if abs(delta_deg) < DEG_PER_STEP:
        return  # smaller than one step - can't move

    # Pick direction
    if delta_deg > 0:
        GPIO.output(DIR_PIN, DIR_POSITIVE)
    else:
        GPIO.output(DIR_PIN, DIR_NEGATIVE)
    time.sleep(0.0005)  # let DIR settle before stepping

    # Number of steps to take
    n_steps = int(round(abs(delta_deg) / DEG_PER_STEP))
    for _ in range(n_steps):
        step_pulse()

    # Update software position based on actual steps taken
    actual_delta = n_steps * DEG_PER_STEP * (1 if delta_deg > 0 else -1)
    current_angle += actual_delta


# --- Camera ---
picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(
    main={"size": (FRAME_W, FRAME_H), "format": "RGB888"}
))
picam2.start()
time.sleep(1)

AUTO_MODE = False

print("Tracker running.")
print("  q = quit | m = toggle auto/manual | a/d = pan | c = recenter")

try:
    while True:
        frame = picam2.capture_array()
        bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        error_x = None
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > MIN_AREA:
                x, y, w, h = cv2.boundingRect(largest)
                cx = x + w // 2
                cy = y + h // 2
                error_x = cx - FRAME_W // 2

                cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(bgr, (cx, cy), 5, (0, 0, 255), -1)

        # --- AUTO mode tracking ---
        if AUTO_MODE and error_x is not None and abs(error_x) > DEADBAND_PX:
            delta = -KP * error_x
            delta = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, delta))
            move_stepper(current_angle + delta)

        # --- Overlay ---
        cv2.line(bgr, (FRAME_W // 2, 0), (FRAME_W // 2, FRAME_H), (255, 255, 255), 1)
        mode_label = "AUTO" if AUTO_MODE else "MANUAL"
        mode_color = (0, 255, 0) if AUTO_MODE else (0, 165, 255)
        cv2.putText(bgr, f"MODE: {mode_label}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, mode_color, 2)
        status = f"err={error_x:+d}px angle={current_angle:+.1f}deg" if error_x is not None \
                 else f"no target angle={current_angle:+.1f}deg"
        cv2.putText(bgr, status, (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        cv2.imshow("Tracker", bgr)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('m'):
            AUTO_MODE = not AUTO_MODE
            print(f"Switched to {'AUTO' if AUTO_MODE else 'MANUAL'} mode")
        elif key == ord('c'):
            move_stepper(STEPPER_START)
        elif not AUTO_MODE:
            if key == ord('a') or key == 81:
                move_stepper(current_angle - MANUAL_STEP_DEG)
            elif key == ord('d') or key == 83:
                move_stepper(current_angle + MANUAL_STEP_DEG)

finally:
    picam2.stop()
    cv2.destroyAllWindows()
    # Hold STEP and DIR LOW, do NOT call GPIO.cleanup()
    # This is the same trick from your test script - prevents floating-pin jitter
    GPIO.output(STEP_PIN, GPIO.LOW)
    GPIO.output(DIR_PIN,  GPIO.LOW)
    print("Pins held LOW. Motor silent.")