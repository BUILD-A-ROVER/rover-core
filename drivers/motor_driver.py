"""
Motor Driver module for Raspberry Pi 4B 6WD / Differential Chassis.
Uses lgpio or gpiozero for dual-channel PWM control with direction pins.
Falls back to a software dummy driver when GPIO libraries are unavailable.
"""

import logging
import threading
from typing import Dict, Any

logger = logging.getLogger("rover_core.motor_driver")

try:
    import lgpio
    LGPIO_AVAILABLE = True
except ImportError:
    lgpio = None
    LGPIO_AVAILABLE = False

try:
    from gpiozero import PWMOutputDevice, DigitalOutputDevice
    GPIOZERO_AVAILABLE = True
except ImportError:
    GPIOZERO_AVAILABLE = False


class MotorDriver:
    """
    Differential dual-channel motor driver abstraction.
    Controls Left and Right channels using PWM for speed and DIR1/DIR2 for direction.
    """

    def __init__(self, pin_config: Dict[str, Any], frequency: int = 1000):
        """
        Initialize motor driver pins and GPIO handles.

        :param pin_config: Dictionary containing 'left_channel' and 'right_channel' pin definitions.
        :param frequency: PWM frequency in Hz (default 1000 Hz).
        """
        self._lock = threading.Lock()
        self.frequency = frequency
        self.is_hardware = False
        self.current_left_duty = 0.0
        self.current_right_duty = 0.0

        left_pins = pin_config.get("left_channel", {})
        right_pins = pin_config.get("right_channel", {})

        self.lpwm_pin = left_pins.get("pwm_pin", 12)
        self.ldir1_pin = left_pins.get("dir1_pin", 5)
        self.ldir2_pin = left_pins.get("dir2_pin", 6)

        self.rpwm_pin = right_pins.get("pwm_pin", 13)
        self.rdir1_pin = right_pins.get("dir1_pin", 22)
        self.rdir2_pin = right_pins.get("dir2_pin", 23)

        self._chip_handle = None
        self._gpiozero_devices = {}

        self._init_gpio()

    def _init_gpio(self) -> None:
        """Initialize GPIO resources via lgpio or gpiozero with dummy fallback."""
        if LGPIO_AVAILABLE:
            try:
                self._chip_handle = lgpio.gpiochip_open(0)
                for pin in [self.ldir1_pin, self.ldir2_pin, self.rdir1_pin, self.rdir2_pin]:
                    lgpio.gpio_claim_output(self._chip_handle, pin, 0)
                for pin in [self.lpwm_pin, self.rpwm_pin]:
                    lgpio.gpio_claim_pwm(self._chip_handle, pin, self.frequency, 0)
                self.is_hardware = True
                logger.info("MotorDriver initialized successfully using lgpio backend.")
                return
            except Exception as e:
                logger.warning(f"lgpio initialization failed ({e}). Trying gpiozero backend.")

        if GPIOZERO_AVAILABLE:
            try:
                self._gpiozero_devices = {
                    "lpwm": PWMOutputDevice(self.lpwm_pin, frequency=self.frequency),
                    "ldir1": DigitalOutputDevice(self.ldir1_pin),
                    "ldir2": DigitalOutputDevice(self.ldir2_pin),
                    "rpwm": PWMOutputDevice(self.rpwm_pin, frequency=self.frequency),
                    "rdir1": DigitalOutputDevice(self.rdir1_pin),
                    "rdir2": DigitalOutputDevice(self.rdir2_pin),
                }
                self.is_hardware = True
                logger.info("MotorDriver initialized successfully using gpiozero backend.")
                return
            except Exception as e:
                logger.warning(f"gpiozero initialization failed ({e}). Falling back to dummy driver.")

        logger.info("MotorDriver running in SOFTWARE DUMMY / SIMULATION mode.")
        self.is_hardware = False

    def set_duty(self, left_pwm: float, right_pwm: float) -> None:
        """
        Set normalized duty cycle for left and right motor channels.

        :param left_pwm: Target normalized duty cycle [-1.0, 1.0] for left motor.
        :param right_pwm: Target normalized duty cycle [-1.0, 1.0] for right motor.
        """
        with self._lock:
            # Clamp inputs to safe [-1.0, 1.0] range
            left_duty = max(-1.0, min(1.0, float(left_pwm)))
            right_duty = max(-1.0, min(1.0, float(right_pwm)))

            self.current_left_duty = left_duty
            self.current_right_duty = right_duty

            if not self.is_hardware:
                logger.debug(f"[DUMMY MOTOR] Set duty -> Left: {left_duty:+.2f}, Right: {right_duty:+.2f}")
                return

            if LGPIO_AVAILABLE and self._chip_handle is not None:
                self._set_lgpio_channel(self.lpwm_pin, self.ldir1_pin, self.ldir2_pin, left_duty)
                self._set_lgpio_channel(self.rpwm_pin, self.rdir1_pin, self.rdir2_pin, right_duty)
            elif GPIOZERO_AVAILABLE and self._gpiozero_devices:
                self._set_gpiozero_channel("lpwm", "ldir1", "ldir2", left_duty)
                self._set_gpiozero_channel("rpwm", "rdir1", "rdir2", right_duty)

    def _set_lgpio_channel(self, pwm_pin: int, dir1_pin: int, dir2_pin: int, duty: float) -> None:
        """Helper to apply duty cycle and direction using lgpio."""
        abs_duty = abs(duty) * 100.0  # lgpio expects 0.0 - 100.0 duty cycle percentage
        if duty > 0.0:
            lgpio.gpio_write(self._chip_handle, dir1_pin, 1)
            lgpio.gpio_write(self._chip_handle, dir2_pin, 0)
        elif duty < 0.0:
            lgpio.gpio_write(self._chip_handle, dir1_pin, 0)
            lgpio.gpio_write(self._chip_handle, dir2_pin, 1)
        else:
            lgpio.gpio_write(self._chip_handle, dir1_pin, 0)
            lgpio.gpio_write(self._chip_handle, dir2_pin, 0)

        lgpio.tx_pwm(self._chip_handle, pwm_pin, self.frequency, abs_duty)

    def _set_gpiozero_channel(self, pwm_key: str, dir1_key: str, dir2_key: str, duty: float) -> None:
        """Helper to apply duty cycle and direction using gpiozero."""
        abs_duty = abs(duty)
        devs = self._gpiozero_devices
        if duty > 0.0:
            devs[dir1_key].on()
            devs[dir2_key].off()
        elif duty < 0.0:
            devs[dir1_key].off()
            devs[dir2_key].on()
        else:
            devs[dir1_key].off()
            devs[dir2_key].off()

        devs[pwm_key].value = abs_duty

    def stop_all(self) -> None:
        """Immediately stop all motor movement and zero out outputs."""
        self.set_duty(0.0, 0.0)
        logger.info("MotorDriver: Emergency stop executed. All motors powered down.")

    def get_current_duty(self) -> Dict[str, float]:
        """Return currently applied duty cycles."""
        with self._lock:
            return {"left": self.current_left_duty, "right": self.current_right_duty}

    def cleanup(self) -> None:
        """Release hardware GPIO resources cleanly."""
        self.stop_all()
        if LGPIO_AVAILABLE and self._chip_handle is not None:
            try:
                lgpio.gpiochip_close(self._chip_handle)
                self._chip_handle = None
            except Exception as e:
                logger.error(f"Error releasing lgpio chip handle: {e}")

        if GPIOZERO_AVAILABLE and self._gpiozero_devices:
            for dev in self._gpiozero_devices.values():
                try:
                    dev.close()
                except Exception as e:
                    logger.error(f"Error closing gpiozero device: {e}")
            self._gpiozero_devices.clear()

        logger.info("MotorDriver resources cleaned up.")
