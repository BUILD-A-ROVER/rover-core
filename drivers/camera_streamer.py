"""
Camera Streamer driver for USB Camera (/dev/video0).
Captures video frames using OpenCV and streams MJPEG over HTTP (default port 8080).
Includes synthetic frame fallback when physical camera hardware is unavailable.
"""

import time
import logging
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from typing import Optional

logger = logging.getLogger("rover_core.camera_streamer")

try:
    import cv2
    import numpy as np
    OPENCV_AVAILABLE = True
except ImportError:
    cv2 = None
    np = None
    OPENCV_AVAILABLE = False


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    """Multi-threaded HTTP server allowing concurrent stream clients."""
    daemon_threads = True


class CameraStreamer:
    """
    OpenCV capture loop with HTTP MJPEG streaming server.
    """

    def __init__(self, device: str = "/dev/video0", port: int = 8080, width: int = 640, height: int = 480):
        """
        Initialize Camera Streamer.

        :param device: Camera device index or path (default: /dev/video0).
        :param port: HTTP stream port (default: 8080).
        :param width: Frame width (default: 640).
        :param height: Frame height (default: 480).
        """
        self.device = device
        self.port = port
        self.width = width
        self.height = height
        self._current_jpeg: Optional[bytes] = None
        self._lock = threading.Lock()
        self._running = False
        self.is_hardware = False
        self._capture_thread: Optional[threading.Thread] = None
        self._httpd: Optional[HTTPServer] = None
        self._server_thread: Optional[threading.Thread] = None

    def start(self) -> None:
        """Start frame capture loop and HTTP server."""
        if self._running:
            return
        self._running = True

        # Start frame capture thread
        self._capture_thread = threading.Thread(target=self._capture_loop, name="CameraCaptureThread", daemon=True)
        self._capture_thread.start()

        # Start HTTP MJPEG server thread
        streamer_self = self

        class StreamHandler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path in ["/", "/stream.mjpeg", "/video"]:
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, pre-check=0, post-check=0, max-age=0")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Connection", "close")
                    self.end_headers()

                    try:
                        while streamer_self._running:
                            frame_data = streamer_self.get_latest_jpeg()
                            if frame_data:
                                self.wfile.write(b"--frame\r\n")
                                self.send_header("Content-Type", "image/jpeg")
                                self.send_header("Content-Length", str(len(frame_data)))
                                self.end_headers()
                                self.wfile.write(frame_data)
                                self.wfile.write(b"\r\n")
                            time.sleep(0.04)  # ~25 FPS max
                    except (ConnectionResetError, BrokenPipeError):
                        pass
                else:
                    self.send_error(404, "Stream endpoint not found. Use /stream.mjpeg")

            def log_message(self, format, *args):
                return  # Suppress noisy HTTP access logs

        try:
            self._httpd = ThreadedHTTPServer(("0.0.0.0", self.port), StreamHandler)
            self._server_thread = threading.Thread(target=self._httpd.serve_forever, name="CameraHttpThread", daemon=True)
            self._server_thread.start()
            logger.info(f"Camera Streamer HTTP server started on http://0.0.0.0:{self.port}/stream.mjpeg")
        except Exception as e:
            logger.error(f"Failed to start Camera HTTP server on port {self.port}: {e}")

    def stop(self) -> None:
        """Stop capture loop and shutdown HTTP server."""
        self._running = False
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()
        logger.info("Camera Streamer stopped.")

    def get_latest_jpeg(self) -> Optional[bytes]:
        """Fetch the latest JPEG encoded frame buffer."""
        with self._lock:
            return self._current_jpeg

    def _capture_loop(self) -> None:
        """Background capture loop from OpenCV VideoCapture or synthetic frame generator."""
        cap = None
        if OPENCV_AVAILABLE:
            try:
                dev_idx = 0 if self.device == "/dev/video0" else self.device
                cap = cv2.VideoCapture(dev_idx)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                    self.is_hardware = True
                    logger.info(f"OpenCV initialized physical camera on {self.device}")
            except Exception as e:
                logger.warning(f"Failed to open OpenCV capture device {self.device}: {e}")
                cap = None

        while self._running:
            if cap and cap.isOpened():
                ret, frame = cap.read()
                if ret and frame is not None:
                    _, jpeg_buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    with self._lock:
                        self._current_jpeg = jpeg_buf.tobytes()
                    time.sleep(0.03)  # ~30 FPS
                    continue

            # Synthetic frame generator fallback
            self.is_hardware = False
            synthetic_jpg = self._generate_synthetic_jpeg()
            with self._lock:
                self._current_jpeg = synthetic_jpg
            time.sleep(0.1)

        if cap and cap.isOpened():
            cap.release()

    def _generate_synthetic_jpeg(self) -> bytes:
        """Generate a synthetic test frame with timestamp overlay when physical camera is missing."""
        if OPENCV_AVAILABLE and np is not None:
            img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            # Add gradient background
            img[:, :] = (40, 25, 25)
            # Draw synthetic track line
            cv2.line(img, (320, 480), (320, 240), (0, 255, 0), 8)
            # Draw overlay text
            timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
            cv2.putText(img, "ROVER MOCK CAMERA STREAM", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(img, f"Time: {timestamp}", (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            _, buf = cv2.imencode(".jpg", img)
            return buf.tobytes()
        else:
            # Bare minimum raw 1x1 GIF/JPEG header byte fallback if OpenCV not installed
            return (
                b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00`\x00`\x00\x00"
                b"\xff\xdb\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\x09\x09"
                b"\x08\n\x0c\x14\r\x0c\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f"
                b"\x1e\x1d\x1a\x1c\x1c $.' \",#\x1c\x1c(7),01444\x1f'9=82<.342"
                b"\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00\xff\xc4\x00"
                b"\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00\x00\x00\x00\x00"
                b"\x00\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09\n\x0b\xff\xda"
                b"\x00\x08\x01\x01\x00\x00?\x00\xbf\x00\xff\xd9"
            )
