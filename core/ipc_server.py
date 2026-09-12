"""
IPC Server for Rover Core.
Exposes JSON message protocol over TCP (port 5555) and Unix Domain Socket (/tmp/rover_ipc.sock).
Handles client drive requests, feeds the watchdog safety daemon, and serves LiDAR & telemetry data.
"""

import os
import sys
import json
import time
import socket
import logging
import threading
from typing import Dict, Any, Optional

from drivers.motor_driver import MotorDriver
from drivers.lidar_bridge import LidarBridge
from drivers.camera_streamer import CameraStreamer
from core.chassis_controller import ChassisController
from core.watchdog import Watchdog

logger = logging.getLogger("rover_core.ipc_server")


class IPCServer:
    """
    Multi-threaded IPC Socket Server supporting JSON request/response communication.
    """

    def __init__(
        self,
        chassis: ChassisController,
        watchdog: Watchdog,
        lidar: LidarBridge,
        camera: CameraStreamer,
        host: str = "0.0.0.0",
        port: int = 5555,
        socket_path: str = "/tmp/rover_ipc.sock",
    ):
        """
        Initialize IPC Server.

        :param chassis: ChassisController instance.
        :param watchdog: Watchdog instance.
        :param lidar: LidarBridge instance.
        :param camera: CameraStreamer instance.
        :param host: TCP bind address (default "0.0.0.0").
        :param port: TCP bind port (default 5555).
        :param socket_path: UNIX domain socket file path (default "/tmp/rover_ipc.sock").
        """
        self.chassis = chassis
        self.watchdog = watchdog
        self.lidar = lidar
        self.camera = camera
        self.host = host
        self.port = port
        self.socket_path = socket_path

        self._running = False
        self._tcp_server_socket: Optional[socket.socket] = None
        self._unix_server_socket: Optional[socket.socket] = None
        self._threads = []

    def start(self) -> None:
        """Start listening for incoming TCP and Unix domain socket client connections."""
        if self._running:
            return
        self._running = True

        # Start TCP Socket Server
        try:
            self._tcp_server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._tcp_server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._tcp_server_socket.bind((self.host, self.port))
            self._tcp_server_socket.listen(10)
            tcp_thread = threading.Thread(target=self._listen_tcp, name="IPCTcpListener", daemon=True)
            tcp_thread.start()
            self._threads.append(tcp_thread)
            logger.info(f"IPC TCP Server listening on {self.host}:{self.port}")
        except Exception as e:
            logger.error(f"Failed to initialize TCP socket on {self.host}:{self.port} - {e}")

        # Start Unix Domain Socket Server (Linux / macOS only)
        if hasattr(socket, "AF_UNIX") and os.name != "nt":
            try:
                if os.path.exists(self.socket_path):
                    os.unlink(self.socket_path)
                self._unix_server_socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                self._unix_server_socket.bind(self.socket_path)
                os.chmod(self.socket_path, 0o777)
                self._unix_server_socket.listen(10)
                unix_thread = threading.Thread(target=self._listen_unix, name="IPCUnixListener", daemon=True)
                unix_thread.start()
                self._threads.append(unix_thread)
                logger.info(f"IPC UNIX Domain Socket listening on {self.socket_path}")
            except Exception as e:
                logger.error(f"Failed to initialize UNIX domain socket on {self.socket_path} - {e}")

    def stop(self) -> None:
        """Shutdown IPC sockets and stop accepting new connections."""
        self._running = False
        if self._tcp_server_socket:
            try:
                self._tcp_server_socket.close()
            except Exception as e:
                logger.warning(f"Error closing TCP server socket: {e}")
        if self._unix_server_socket:
            try:
                self._unix_server_socket.close()
            except Exception as e:
                logger.warning(f"Error closing UNIX server socket: {e}")
            if os.path.exists(self.socket_path):
                try:
                    os.unlink(self.socket_path)
                except Exception:
                    pass
        logger.info("IPC Server shut down.")

    def _listen_tcp(self) -> None:
        """Listener loop for incoming TCP connections."""
        while self._running:
            try:
                client_sock, addr = self._tcp_server_socket.accept()
                logger.debug(f"IPC TCP Client connected from {addr}")
                handler = threading.Thread(
                    target=self._handle_client, args=(client_sock,), name=f"IPCClientHandler-{addr}", daemon=True
                )
                handler.start()
            except Exception as e:
                if self._running:
                    logger.debug(f"TCP accept loop exception: {e}")

    def _listen_unix(self) -> None:
        """Listener loop for incoming Unix Domain Socket connections."""
        while self._running:
            try:
                client_sock, _ = self._unix_server_socket.accept()
                logger.debug("IPC UNIX Client connected")
                handler = threading.Thread(
                    target=self._handle_client, args=(client_sock,), name="IPCUnixClientHandler", daemon=True
                )
                handler.start()
            except Exception as e:
                if self._running:
                    logger.debug(f"UNIX accept loop exception: {e}")

    def _handle_client(self, client_sock: socket.socket) -> None:
        """Client connection message handler loop."""
        client_sock.settimeout(2.0)
        buffer = ""
        try:
            while self._running:
                try:
                    data = client_sock.recv(4096)
                    if not data:
                        break
                    buffer += data.decode("utf-8")
                    while "\n" in buffer:
                        line, buffer = buffer.split("\n", 1)
                        if line.strip():
                            response = self.process_command(line.strip())
                            resp_json = json.dumps(response) + "\n"
                            client_sock.sendall(resp_json.encode("utf-8"))
                except socket.timeout:
                    continue
                except (ConnectionResetError, BrokenPipeError):
                    break
        except Exception as e:
            logger.debug(f"Client handler exception: {e}")
        finally:
            try:
                client_sock.close()
            except Exception:
                pass

    def process_command(self, raw_cmd: str) -> Dict[str, Any]:
        """
        Parse and dispatch JSON command string.

        :param raw_cmd: JSON string representing command message.
        :return: Response dictionary.
        """
        try:
            cmd = json.loads(raw_cmd)
        except Exception as e:
            return {"status": "error", "message": f"Invalid JSON format: {str(e)}"}

        action = cmd.get("action", "").lower()

        if action == "ping":
            return {"status": "pong", "timestamp": time.time()}

        elif action == "drive":
            linear = float(cmd.get("linear", 0.0))
            angular = float(cmd.get("angular", 0.0))

            # Feed watchdog to signify active control
            self.watchdog.feed()

            left_duty, right_duty = self.chassis.move(linear, angular)
            return {
                "status": "ok",
                "command": {"linear": linear, "angular": angular},
                "applied_duty": {"left": left_duty, "right": right_duty},
                "watchdog_active": self.watchdog.is_healthy(),
            }

        elif action == "stop":
            self.chassis.stop()
            return {"status": "ok", "message": "Chassis stopped"}

        elif action == "get_lidar":
            ranges = self.lidar.get_ranges()
            return {"status": "ok", "count": len(ranges), "ranges": ranges}

        elif action == "get_status":
            duties = self.chassis.motor_driver.get_current_duty()
            return {
                "status": "ok",
                "timestamp": time.time(),
                "battery_voltage": 11.4,  # Nominal telemetry value or hardware ADC read
                "watchdog_ok": self.watchdog.is_healthy(),
                "hardware_health": {
                    "motor_driver_hw": self.chassis.motor_driver.is_hardware,
                    "lidar_hw": self.lidar.is_hardware,
                    "camera_hw": self.camera.is_hardware,
                },
                "current_duties": duties,
            }

        else:
            return {"status": "error", "message": f"Unknown action: {action}"}


def main():
    """Main entrypoint for rover-core IPC service."""
    import yaml

    logging.basicConfig(
        level=logging.INFO,
        format="[%(asctime)s] [%(levelname)s] [%(name)s]: %(message)s",
        handlers=[logging.StreamHandler(sys.stdout)],
    )

    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    config_dir = os.path.join(base_dir, "config")

    pinout_file = os.path.join(config_dir, "pinout_mapping.yaml")
    safety_file = os.path.join(config_dir, "safety_limits.yaml")

    pinout_cfg = {}
    safety_cfg = {}

    if os.path.exists(pinout_file):
        with open(pinout_file, "r") as f:
            pinout_cfg = yaml.safe_load(f)

    if os.path.exists(safety_file):
        with open(safety_file, "r") as f:
            safety_cfg = yaml.safe_load(f)

    motor_driver = MotorDriver(pinout_cfg.get("motor_pins", {}), frequency=safety_cfg.get("motors", {}).get("pwm_frequency_hz", 1000))
    chassis = ChassisController(motor_driver, safety_cfg)
    watchdog = Watchdog(timeout_ms=safety_cfg.get("watchdog", {}).get("watchdog_timeout_ms", 300), on_timeout_callback=chassis.stop)

    lidar = LidarBridge(
        port=pinout_cfg.get("sensors", {}).get("lidar_serial_port", "/dev/ttyUSB0"),
        baudrate=pinout_cfg.get("sensors", {}).get("lidar_baudrate", 115200),
    )

    camera = CameraStreamer(
        device=pinout_cfg.get("sensors", {}).get("camera_device", "/dev/video0"),
        port=8080,
    )

    # Start subsystem daemons
    watchdog.start()
    lidar.start()
    camera.start()

    ipc_cfg = safety_cfg.get("ipc", {})
    ipc_server = IPCServer(
        chassis=chassis,
        watchdog=watchdog,
        lidar=lidar,
        camera=camera,
        host=ipc_cfg.get("host", "0.0.0.0"),
        port=ipc_cfg.get("port", 5555),
        socket_path=ipc_cfg.get("socket_path", "/tmp/rover_ipc.sock"),
    )

    ipc_server.start()
    logger.info("ROVER-CORE HAL & Safety Daemon is fully operational.")

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        logger.info("Shutdown signal received. Terminating rover-core...")
    finally:
        ipc_server.stop()
        camera.stop()
        lidar.stop()
        watchdog.stop()
        motor_driver.cleanup()
        logger.info("Rover-core cleanup complete.")


if __name__ == "__main__":
    main()
