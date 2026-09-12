"""
Watchdog Safety Daemon for Rover Core.
Monitors client heartbeat signals. If no valid heartbeat/drive command is received within
the safe timeout window (default 300 ms), it immediately halts all motors to prevent runaway hardware.
"""

import time
import logging
import threading
from typing import Callable, Optional

logger = logging.getLogger("rover_core.watchdog")


class Watchdog:
    """
    Heartbeat monitoring daemon with callback execution on timeout.
    """

    def __init__(self, timeout_ms: float = 300.0, on_timeout_callback: Optional[Callable[[], None]] = None):
        """
        Initialize Watchdog daemon.

        :param timeout_ms: Maximum permitted silent interval in milliseconds (default: 300 ms).
        :param on_timeout_callback: Callback function executed when heartbeat expires (e.g. motor_driver.stop_all).
        """
        self.timeout_sec = timeout_ms / 1000.0
        self.on_timeout_callback = on_timeout_callback
        self._last_heartbeat = time.time()
        self._lock = threading.Lock()
        self._running = False
        self._triggered = False
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        """Start the watchdog daemon thread."""
        if self._running:
            return
        self._running = True
        self._triggered = False
        self.feed()  # Reset heartbeat timer on startup
        self._thread = threading.Thread(target=self._monitor_loop, name="WatchdogDaemonThread", daemon=True)
        self._thread.start()
        logger.info(f"Watchdog daemon started with {self.timeout_sec * 1000.0:.1f} ms timeout threshold.")

    def stop(self) -> None:
        """Stop the watchdog daemon thread."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        logger.info("Watchdog daemon stopped.")

    def feed(self) -> None:
        """Feed the watchdog to refresh the heartbeat timestamp and reset alarm state."""
        with self._lock:
            self._last_heartbeat = time.time()
            if self._triggered:
                logger.info("Watchdog recovered: valid heartbeat received.")
                self._triggered = False

    def is_healthy(self) -> bool:
        """Check if heartbeat is active and within timeout threshold."""
        with self._lock:
            elapsed = time.time() - self._last_heartbeat
            return (elapsed <= self.timeout_sec) and not self._triggered

    def _monitor_loop(self) -> None:
        """Continuous background loop monitoring elapsed heartbeat time."""
        check_interval = min(0.05, self.timeout_sec / 4.0)

        while self._running:
            with self._lock:
                elapsed = time.time() - self._last_heartbeat
                if elapsed > self.timeout_sec and not self._triggered:
                    self._triggered = True
                    logger.warning(
                        f"WATCHDOG TIMEOUT TRIGGERED! No heartbeat for {elapsed * 1000.0:.1f} ms "
                        f"(threshold: {self.timeout_sec * 1000.0:.1f} ms). Stopping rover."
                    )
                    if self.on_timeout_callback:
                        try:
                            self.on_timeout_callback()
                        except Exception as e:
                            logger.error(f"Error executing watchdog timeout callback: {e}")

            time.sleep(check_interval)
