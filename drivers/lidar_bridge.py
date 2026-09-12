"""
LiDAR Bridge driver for RPLidar A1M8 connected via serial (/dev/ttyUSB0).
Maintains a threaded background reader updating a 360-degree distance array in meters.
Handles physical disconnects, serial resets, and mock fallback mode gracefully.
"""

import math
import time
import logging
import threading
from typing import List, Optional

logger = logging.getLogger("rover_core.lidar_bridge")

try:
    from rplidar import RPLidar, RPLidarException
    RPLIDAR_AVAILABLE = True
except ImportError:
    try:
        from rplidar_roboticia import RPLidar, RPLidarException
        RPLIDAR_AVAILABLE = True
    except ImportError:
        RPLidar = None
        RPLidarException = Exception
        RPLIDAR_AVAILABLE = False


class LidarBridge:
    """
    Threaded RPLidar driver providing a continuous 360-degree range measurement array.
    Angles map to 0..359 degrees (0 = front, 90 = right, 180 = rear, 270 = left).
    """

    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 115200):
        """
        Initialize LiDAR bridge driver.

        :param port: Serial port path (default: /dev/ttyUSB0).
        :param baudrate: Serial baud rate (default: 115200).
        """
        self.port = port
        self.baudrate = baudrate
        self._ranges: List[float] = [float("inf")] * 360
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.is_hardware = False
        self._lidar_obj = None

    def start(self) -> None:
        """Start the background scanning loop."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._scan_loop, name="LidarScanThread", daemon=True)
        self._thread.start()
        logger.info(f"LiDAR Bridge starting on port {self.port} at {self.baudrate} baud.")

    def stop(self) -> None:
        """Stop background scanning loop and disconnect serial connection."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._close_hardware()
        logger.info("LiDAR Bridge stopped.")

    def get_ranges(self) -> List[float]:
        """
        Thread-safe fetch of current 360-degree range scan array.

        :return: List of 360 float range values in meters (inf if clear or undetected).
        """
        with self._lock:
            return list(self._ranges)

    def _close_hardware(self) -> None:
        """Safely stop motor and disconnect RPLidar object."""
        if self._lidar_obj is not None:
            try:
                self._lidar_obj.stop()
                self._lidar_obj.stop_motor()
                self._lidar_obj.disconnect()
            except Exception as e:
                logger.warning(f"Error during LiDAR hardware disconnect: {e}")
            finally:
                self._lidar_obj = None
        self.is_hardware = False

    def _scan_loop(self) -> None:
        """Background thread executing continuous scan acquisition or synthetic mock generation."""
        while self._running:
            if RPLIDAR_AVAILABLE:
                try:
                    logger.info(f"Connecting to RPLidar hardware at {self.port}...")
                    self._lidar_obj = RPLidar(self.port, baudrate=self.baudrate, timeout=3.0)
                    self._lidar_obj.start_motor()
                    self.is_hardware = True
                    logger.info("LiDAR hardware connection established successfully.")

                    for scan in self._lidar_obj.iter_scans(max_buf_meas=500):
                        if not self._running:
                            break

                        temp_ranges = list(self.get_ranges())
                        for measurement in scan:
                            if len(measurement) >= 3:
                                quality, angle, dist_mm = measurement[0], measurement[1], measurement[2]
                                if dist_mm > 0:
                                    angle_deg = int(math.floor(angle)) % 360
                                    dist_m = dist_mm / 1000.0  # Convert mm to meters
                                    temp_ranges[angle_deg] = dist_m

                        with self._lock:
                            self._ranges = temp_ranges

                except (RPLidarException, Exception) as e:
                    logger.error(f"LiDAR hardware exception: {e}. Retrying in 2 seconds...")
                    self._close_hardware()
                    time.sleep(2.0)
            else:
                # Fallback synthetic scan generator for non-hardware environments
                self.is_hardware = False
                temp_ranges = [10.0] * 360  # Default clear open space (10m)
                # Inject a synthetic wall obstacle at 0 degrees (0.8m) and 45 degrees (1.2m)
                temp_ranges[0] = 0.8
                temp_ranges[1] = 0.85
                temp_ranges[359] = 0.85
                temp_ranges[45] = 1.2

                with self._lock:
                    self._ranges = temp_ranges

                time.sleep(0.1)  # 10Hz simulated update rate
