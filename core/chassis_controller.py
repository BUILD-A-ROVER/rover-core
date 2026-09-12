"""
Chassis Controller module for 6WD / Differential Rover Kinematics.
Converts target twist commands (linear velocity v, angular velocity w) into left/right motor PWM duties.
Enforces strict speed clamps defined in safety_limits.yaml.
"""

import logging
from typing import Dict, Any, Tuple
from drivers.motor_driver import MotorDriver

logger = logging.getLogger("rover_core.chassis_controller")


class ChassisController:
    """
    Differential Drive Kinematics & Velocity Controller.
    """

    def __init__(self, motor_driver: MotorDriver, safety_limits: Dict[str, Any]):
        """
        Initialize Chassis Controller with motor driver and safety limits configuration.

        :param motor_driver: MotorDriver instance.
        :param safety_limits: Dictionary parsed from config/safety_limits.yaml.
        """
        self.motor_driver = motor_driver
        self.config = safety_limits

        kinematics = self.config.get("kinematics", {})
        self.max_linear = float(kinematics.get("max_linear_velocity", 0.6))
        self.min_linear = float(kinematics.get("min_linear_velocity", -0.6))
        self.max_angular = float(kinematics.get("max_angular_velocity", 1.2))
        self.min_angular = float(kinematics.get("min_angular_velocity", -1.2))
        self.wheel_base = float(kinematics.get("wheel_base", 0.24))
        self.wheel_radius = float(kinematics.get("wheel_radius", 0.042))

        motors = self.config.get("motors", {})
        self.min_duty_threshold = float(motors.get("min_duty_threshold", 0.1))
        self.max_duty_cycle = float(motors.get("max_duty_cycle", 1.0))

    def move(self, linear_v: float, angular_w: float) -> Tuple[float, float]:
        """
        Command chassis movement using linear (m/s) and angular (rad/s) velocities.

        :param linear_v: Target linear velocity in m/s.
        :param angular_w: Target angular velocity in rad/s.
        :return: Tuple of calculated (left_duty, right_duty).
        """
        # Clamp inputs to safe thresholds
        clamped_v = max(self.min_linear, min(self.max_linear, float(linear_v)))
        clamped_w = max(self.min_angular, min(self.max_angular, float(angular_w)))

        # Differential kinematics equations:
        # v_left  = v - (w * wheel_base / 2.0)
        # v_right = v + (w * wheel_base / 2.0)
        v_left = clamped_v - (clamped_w * self.wheel_base / 2.0)
        v_right = clamped_v + (clamped_w * self.wheel_base / 2.0)

        # Normalize velocity relative to max achievable linear velocity
        left_duty = v_left / self.max_linear
        right_duty = v_right / self.max_linear

        # Apply absolute upper duty cycle clamp
        left_duty = max(-self.max_duty_cycle, min(self.max_duty_cycle, left_duty))
        right_duty = max(-self.max_duty_cycle, min(self.max_duty_cycle, right_duty))

        # Deadzone handling to prevent motor stutter/hum below minimum threshold
        if 0.0 < abs(left_duty) < self.min_duty_threshold:
            left_duty = 0.0
        if 0.0 < abs(right_duty) < self.min_duty_threshold:
            right_duty = 0.0

        # Dispatch command to underlying motor driver
        self.motor_driver.set_duty(left_duty, right_duty)
        return left_duty, right_duty

    def stop(self) -> None:
        """Emergency stop chassis movement."""
        self.motor_driver.stop_all()

    def get_kinematic_limits(self) -> Dict[str, float]:
        """Get currently enforced velocity limits."""
        return {
            "max_linear_velocity": self.max_linear,
            "max_angular_velocity": self.max_angular,
            "wheel_base": self.wheel_base,
            "wheel_radius": self.wheel_radius,
        }
