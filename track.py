#!/usr/bin/env python3

import os
os.environ["GPIOZERO_PIN_FACTORY"] = "lgpio"

import cv2
import numpy as np
import gpiozero
import time
import threading
from picamera2 import Picamera2

# --- Camera / detection ---
FRAME_W, FRAME_H = 640, 480
HSV_LOWER = np.array([0, 120, 100])
HSV_UPPER = np.array([15, 255, 255])
MIN_AREA = 500

# --- Servo ---
SERVO_PIN = 14
SERVO_MIN = -60.0           # NARROWED from -90 to avoid stall at end-stops
SERVO_MAX = 60.0            # NARROWED from +90
SERVO_START = 0.0

# --- Control ---
KP = 0.03                   # gentler gain
DEADBAND_PX = 30            # was 100 - 30 is more responsive but still stable
MAX_STEP_DEG = 1.0          # smaller per-step to limit current
MANUAL_STEP_DEG = 2.0       # was undefined - now defined

# --- Current-spike protection ---
SERVO_UPDATE_INTERVAL = 0.15   # seconds - minimum time between any servo commands
DETACH_DELAY = 0.25            # seconds after last move before going limp

# Servo created with explicit pulse widths to keep it well within safe range
servo = gpiozero.AngularServo(
    SERVO_PIN,
    min_angle=SERVO_MIN,
    max_angle=SERVO_MAX,
    min_pulse_width=1.0/1000,    # 1.0ms (vs default 1.0ms - same, but explicit)
    max_pulse_width=2.0/1000,    # 2.0ms (vs default 2.0ms)
#     initial_value=None           # don't drive on startup
)
current_angle = SERVO_START
last_command_time = 0.0
detach_timer = None

picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(
    main={"size": (FRAME_W, FRAME_H), "format": "RGB888"}
))
picam2.start()
time.sleep(1)

AUTO_MODE = False

print("Tracker running.")
print("  q = quit")
print("  m = toggle auto/manual mode")
print("  a / left = pan left  (manual)")
print("  d / right = pan right (manual)")
print("  c = recenter servo")


def move_servo(target_angle):
    """
    Rate-limited, current-aware servo command.
    - Skips if called too soon after last command (rate limit)
    - Skips if change is trivial
    - Schedules a detach after movement settles
    """
    global current_angle, last_command_time, detach_timer

    now = time.monotonic()
    if now - last_command_time < SERVO_UPDATE_INTERVAL:
        return  # rate limit - don't spam the servo

    target_angle = max(SERVO_MIN, min(SERVO_MAX, target_angle))
    if abs(target_angle - current_angle) < 0.5:
        return  # change too small to bother

    servo.angle = target_angle
    current_angle = target_angle
    last_command_time = now

    # Cancel any pending detach and schedule a new one
    if detach_timer is not None:
        detach_timer.cancel()
    detach_timer = threading.Timer(DETACH_DELAY, servo.detach)
    detach_timer.start()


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

        # --- AUTO mode: track target ---
        if AUTO_MODE and error_x is not None and abs(error_x) > DEADBAND_PX:
            delta = -KP * error_x
            delta = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, delta))
            move_servo(current_angle + delta)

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
            move_servo(SERVO_START)
        elif not AUTO_MODE:
            if key == ord('a') or key == 81:
                move_servo(current_angle - MANUAL_STEP_DEG)
            elif key == ord('d') or key == 83:
                move_servo(current_angle + MANUAL_STEP_DEG)

finally:
    if detach_timer is not None:
        detach_timer.cancel()
    picam2.stop()
    cv2.destroyAllWindows()
    try:
        servo.angle = SERVO_START
        time.sleep(0.5)
    except Exception:
        pass
    servo.close()