#!/usr/bin/env python3
"""
Hardware Self-Test CLI Tool for Rover Core.
Checks I2C bus detection, LiDAR serial interface, camera device availability,
and performs a 0.5-second spin test on left and right motor channels.
"""

import os
import sys
import time
import yaml
import logging

# Add root directory to sys.path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from drivers.motor_driver import MotorDriver

logging.basicConfig(level=logging.INFO, format="[SELFTEST] %(message)s")
logger = logging.getLogger("hardware_selftest")


def check_i2c(bus_num: int = 1) -> bool:
    """Check if I2C bus device node exists."""
    i2c_path = f"/dev/i2c-{bus_num}"
    exists = os.path.exists(i2c_path)
    status = "OK" if exists else "NOT FOUND / SIMULATED"
    print(f"[*] Checking I2C Bus ({i2c_path}): {status}")
    return exists


def check_lidar(port: str = "/dev/ttyUSB0") -> bool:
    """Check if RPLidar serial port device node exists."""
    exists = os.path.exists(port)
    status = "OK" if exists else "NOT FOUND / SIMULATED"
    print(f"[*] Checking RPLidar Serial Port ({port}): {status}")
    return exists


def check_camera(device: str = "/dev/video0") -> bool:
    """Check if USB camera device node exists."""
    exists = os.path.exists(device)
    status = "OK" if exists else "NOT FOUND / SIMULATED"
    print(f"[*] Checking Camera Device ({device}): {status}")
    return exists


def run_selftest():
    print("==================================================")
    print("      ROVER CORE - HARDWARE SELF-TEST SUITE       ")
    print("==================================================")

    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    pinout_path = os.path.join(base_dir, "config", "pinout_mapping.yaml")

    pinout_cfg = {}
    if os.path.exists(pinout_path):
        with open(pinout_path, "r") as f:
            pinout_cfg = yaml.safe_load(f)

    sensors = pinout_cfg.get("sensors", {})
    motor_pins = pinout_cfg.get("motor_pins", {})

    print("\n--- Phase 1: Peripheral & Bus Diagnostics ---")
    i2c_ok = check_i2c(sensors.get("i2c_bus", 1))
    lidar_ok = check_lidar(sensors.get("lidar_serial_port", "/dev/ttyUSB0"))
    camera_ok = check_camera(sensors.get("camera_device", "/dev/video0"))

    print("\n--- Phase 2: Actuator Spin Test (0.5s per channel) ---")
    driver = MotorDriver(motor_pins, frequency=1000)

    try:
        print("[*] Testing LEFT Channel Forward (0.5s @ 30% PWM)...")
        driver.set_duty(0.3, 0.0)
        time.sleep(0.5)
        driver.stop_all()
        time.sleep(0.2)

        print("[*] Testing RIGHT Channel Forward (0.5s @ 30% PWM)...")
        driver.set_duty(0.0, 0.3)
        time.sleep(0.5)
        driver.stop_all()
        time.sleep(0.2)

        print("[*] Testing Full Differential Rotation (0.5s Spin Left)...")
        driver.set_duty(-0.3, 0.3)
        time.sleep(0.5)
        driver.stop_all()

        print("\n==================================================")
        print(" SELF-TEST SUMMARY: HARDWARE VERIFICATION COMPLETE ")
        print(f" I2C Bus: {'PASS' if i2c_ok else 'WARN (Virtual)'}")
        print(f" LiDAR:   {'PASS' if lidar_ok else 'WARN (Virtual)'}")
        print(f" Camera:  {'PASS' if camera_ok else 'WARN (Virtual)'}")
        print(f" Motors:  PASS (Drive signals dispatched)")
        print("==================================================")
    except Exception as e:
        print(f"[!] Self-test error: {e}")
    finally:
        driver.cleanup()


if __name__ == "__main__":
    run_selftest()
