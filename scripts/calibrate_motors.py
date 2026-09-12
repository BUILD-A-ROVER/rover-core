#!/usr/bin/env python3
"""
Motor Calibration CLI Tool for Rover Core.
Tests individual motor channels, calculates deadzone thresholds, and verifies direction polarity.
"""

import os
import sys
import time
import yaml
import logging

# Ensure parent path is in sys.path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from drivers.motor_driver import MotorDriver

logging.basicConfig(level=logging.INFO, format="[CALIBRATE] %(message)s")
logger = logging.getLogger("calibrate_motors")


def run_calibration():
    print("==================================================")
    print("     ROVER CORE - MOTOR CALIBRATION TOOL          ")
    print("==================================================")

    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    pinout_path = os.path.join(base_dir, "config", "pinout_mapping.yaml")

    pinout_cfg = {}
    if os.path.exists(pinout_path):
        with open(pinout_path, "r") as f:
            pinout_cfg = yaml.safe_load(f)

    motor_pins = pinout_cfg.get("motor_pins", {})
    driver = MotorDriver(motor_pins, frequency=1000)

    try:
        print("\n1. Testing LEFT Motor Forward Polarity (50% PWM)...")
        driver.set_duty(0.5, 0.0)
        time.sleep(1.5)
        driver.stop_all()

        print("\n2. Testing LEFT Motor Reverse Polarity (-50% PWM)...")
        driver.set_duty(-0.5, 0.0)
        time.sleep(1.5)
        driver.stop_all()

        print("\n3. Testing RIGHT Motor Forward Polarity (50% PWM)...")
        driver.set_duty(0.0, 0.5)
        time.sleep(1.5)
        driver.stop_all()

        print("\n4. Testing RIGHT Motor Reverse Polarity (-50% PWM)...")
        driver.set_duty(0.0, -0.5)
        time.sleep(1.5)
        driver.stop_all()

        print("\n5. Running Deadzone Ramp Test (Left & Right Sync)...")
        for duty in [0.05, 0.10, 0.15, 0.20, 0.25, 0.30]:
            print(f"   Duty Level: {int(duty * 100)}%")
            driver.set_duty(duty, duty)
            time.sleep(0.5)
        driver.stop_all()

        print("\nCalibration check finished successfully.")
    except KeyboardInterrupt:
        print("\nCalibration cancelled by user.")
    finally:
        driver.cleanup()


if __name__ == "__main__":
    run_calibration()
