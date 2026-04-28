#!/usr/bin/env python3
"""
Stepper motor sanity test.
Spins the motor 200 steps (one full revolution at full-step mode) one direction,
pauses, then spins back. If you see smooth rotation, wiring is good.
"""
import RPi.GPIO as GPIO
import time

STEP_PIN = 20
DIR_PIN = 21
STEPS_PER_REV = 200    # NEMA 17 standard
STEP_DELAY = 0.005     # seconds between step pulses (slower = more torque, less skip)

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
GPIO.setup(STEP_PIN, GPIO.OUT)
GPIO.setup(DIR_PIN, GPIO.OUT)

def step(n, direction):
    GPIO.output(DIR_PIN, direction)
    time.sleep(0.001)  # let DIR settle before stepping
    for _ in range(n):
        GPIO.output(STEP_PIN, GPIO.HIGH)
        time.sleep(STEP_DELAY / 2)
        GPIO.output(STEP_PIN, GPIO.LOW)
        time.sleep(STEP_DELAY / 2)

try:
    print("Forward 1 revolution...")
    step(STEPS_PER_REV, GPIO.HIGH)
    time.sleep(1)
    print("Reverse 1 revolution...")
    step(STEPS_PER_REV, GPIO.LOW)
    time.sleep(1)
    print("Done.")
finally:
    GPIO.cleanup()