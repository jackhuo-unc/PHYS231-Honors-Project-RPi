#!/usr/bin/env python3

# import os
# os.environ["GPIOZERO_PIN_FACTORY"] = "lgpio"

import cv2
import numpy as np
import gpiozero
import time
from picamera2 import Picamera2

import threading

detach_timer = None

FRAME_W, FRAME_H = 640, 480
HSV_LOWER = np.array([0, 120, 100]) #bright orange/red
HSV_UPPER = np.array([15, 255, 255])
MIN_AREA = 500

SERVO_PIN = 14
SERVO_MIN = -90.0
SERVO_MAX = 90.0
SERVO_START = 0.0

KP = 0.05
DEADBAND_PX = 100
MAX_STEP_DEG = 1.5

servo = gpiozero.AngularServo(SERVO_PIN, min_angle = SERVO_MIN, max_angle = SERVO_MAX)
servo.angle = SERVO_START
current_angle = SERVO_START
time.sleep(1)

picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(
    main={"size": (FRAME_W, FRAME_H), "format": "RGB888"}
    ))
picam2.start()
time.sleep(1)

AUTO_MODE = True   # True = camera tracking, False = keyboard control

print("Tracker running.")
print("  q = quit")
print("  m = toggle auto/manual mode")
print("  a / left arrow  = pan left  (manual mode)")
print("  d / right arrow = pan right (manual mode)")
print("  c = recenter servo")

def move_servo(target_angle):
    """Clamp and command servo."""
    global current_angle, detach_timer
    target_angle = max(SERVO_MIN, min(SERVO_MAX, target_angle))
    if abs(target_angle - current_angle) < 0.5:   # don't bother with tiny changes
        return
    servo.angle = target_angle
    current_angle = target_angle
    
    # Cancel any pending detach
    if detach_timer is not None:
        detach_timer.cancel()
    # Schedule a detach 0.3s after the last command
    detach_timer = threading.Timer(0.3, servo.detach)
    detach_timer.start()

try:
    while True:
        frame = picam2.capture_array()
        bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        
        mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
        mask = cv2.erode(mask, None, iterations = 2)
        mask = cv2.dilate(mask, None, iterations = 2)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        error_x = None
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > MIN_AREA:
                x,y,w,h = cv2.boundingRect(largest)
                cx = x + w // 2
                cy = y + h // 2
                error_x = cx - FRAME_W // 2
                
                cv2.rectangle(bgr, (x,y), (x+w,y+h), (0,255,0), 2)
                cv2.circle(bgr, (cx,cy), 5, (0,0,255), -1)
        
        if error_x is not None and abs(error_x) > DEADBAND_PX:
            delta = -KP * error_x
            
            delta = max(-MAX_STEP_DEG, min(MAX_STEP_DEG, delta))
            
            new_angle = current_angle + delta
            new_angle = max(SERVO_MIN, min(SERVO_MAX, new_angle))
            
            print("new angle", new_angle)
            
#             servo.angle = new_angle
#             current_angle = new_angle
            
        cv2.line(bgr, (FRAME_W // 2, 0), (FRAME_W // 2, FRAME_H), (255, 255, 255), 1)
        status = f"err={error_x:+d}px angle={current_angle:+.1f}deg" if error_x is not None \
                 else f"no target angle={current_angle:+.1f}deg"
        cv2.putText(bgr, status, (10,30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255), 2)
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
            # Manual mode: a/d or arrow keys nudge the servo
            # OpenCV arrow key codes: left=81, right=83 (Linux)
            if key == ord('a') or key == 81:
                move_servo(current_angle - MANUAL_STEP_DEG)
            elif key == ord('d') or key == 83:
                move_servo(current_angle + MANUAL_STEP_DEG)
                
finally:
    picam2.stop()
    cv2.destroyAllWindows()
    servo.angle = SERVO_START
    time.sleep(1)
    servo.close()