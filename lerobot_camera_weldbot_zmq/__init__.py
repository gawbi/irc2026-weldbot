"""LeRobot camera fed by WeldBot's shared ZMQ camera publisher (weldbot/camera_zmq.py).

One process owns the USB cameras and publishes [role, meta-json, jpeg] on tcp 5558, so
lerobot-record, the camera web page (8770) and the collection server can all watch the
same frames at once. LeRobot's own "zmq" camera expects a different (base64-JSON)
message, hence this small adapter.

    --robot.cameras="{top: {type: weldbot_zmq, role: top, width: 640, height: 480, fps: 30}}"

The module is top-level and holds both classes so LeRobot's
make_device_from_device_class finds WeldbotZMQCamera next to WeldbotZMQCameraConfig.
Import it before lerobot parses its arguments (scripts/record_lerobot.py does).
"""
from dataclasses import dataclass
import json
import threading
import time

import cv2
import numpy as np
import zmq
from lerobot.cameras.camera import Camera
from lerobot.cameras.configs import CameraConfig, ColorMode
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

__all__ = ["WeldbotZMQCameraConfig", "WeldbotZMQCamera"]


@CameraConfig.register_subclass("weldbot_zmq")
@dataclass(kw_only=True)
class WeldbotZMQCameraConfig(CameraConfig):
    role: str = "top"
    endpoint: str = "tcp://127.0.0.1:5558"
    color_mode: ColorMode = ColorMode.RGB
    timeout_ms: int = 3000

    def __post_init__(self) -> None:
        self.color_mode = ColorMode(self.color_mode)
        if not self.role:
            raise ValueError("`role` cannot be empty")
        if self.timeout_ms <= 0:
            raise ValueError("`timeout_ms` must be positive")


class WeldbotZMQCamera(Camera):
    def __init__(self, config: WeldbotZMQCameraConfig):
        super().__init__(config)
        self.config = config
        self._context = None
        self._thread = None
        self._stop = threading.Event()
        self._new = threading.Condition()
        self._frame = None
        self._received = 0.0
        self._seq = 0
        self._consumed = 0
        self._error = "no frame yet"

    def __str__(self) -> str:
        return f"WeldbotZMQCamera({self.config.role}@{self.config.endpoint})"

    @property
    def is_connected(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @staticmethod
    def find_cameras():
        return [{"type": "weldbot_zmq", "role": role} for role in ("top", "wrist", "front")]

    def connect(self, warmup: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")
        self._context = zmq.Context()
        socket = self._context.socket(zmq.SUB)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.RCVTIMEO, 200)
        socket.setsockopt(zmq.SUBSCRIBE, self.config.role.encode())
        socket.connect(self.config.endpoint)
        self._stop.clear()
        self._seq = self._consumed = 0
        self._frame = None
        # The socket is used only by the reader thread from here on.
        self._thread = threading.Thread(target=self._read_loop, args=(socket,), daemon=True,
                                        name=f"weldbot-zmq-{self.config.role}")
        self._thread.start()
        try:
            frame = self.async_read(timeout_ms=self.config.timeout_ms)
        except Exception:
            self.disconnect()
            raise
        height, width = frame.shape[:2]
        if (self.width, self.height) not in ((None, None), (width, height)):
            self.disconnect()
            raise ValueError(f"{self}: publisher sends {width}x{height}, config expects {self.width}x{self.height}")
        self.width, self.height = width, height

    def _read_loop(self, socket) -> None:
        role = self.config.role.encode()
        try:
            while not self._stop.is_set():
                try:
                    parts = socket.recv_multipart()
                except zmq.Again:
                    continue
                # Keep only the newest queued message.
                while True:
                    try:
                        parts = socket.recv_multipart(zmq.NOBLOCK)
                    except zmq.Again:
                        break
                if len(parts) != 3 or parts[0] != role:
                    continue  # prefix match, e.g. "top" also matches "topX"
                meta, jpeg = json.loads(parts[1]), parts[2]
                if not meta.get("connected") or not jpeg:
                    self._error = meta.get("error") or "publisher reports camera disconnected"
                    continue
                image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    self._error = "JPEG decode failed"
                    continue
                if self.config.color_mode == ColorMode.RGB:
                    image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                with self._new:
                    self._frame, self._received = image, time.monotonic()
                    self._seq += 1
                    self._error = None
                    self._new.notify_all()
        finally:
            socket.close()

    def read(self) -> np.ndarray:
        return self.async_read(timeout_ms=self.config.timeout_ms)

    def async_read(self, timeout_ms: float = 200) -> np.ndarray:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        with self._new:
            if not self._new.wait_for(lambda: self._seq > self._consumed, timeout=timeout_ms / 1000):
                raise TimeoutError(f"{self}: no new frame within {timeout_ms:.0f} ms ({self._error})")
            self._consumed = self._seq
            return self._frame

    def read_latest(self, max_age_ms: int = 500) -> np.ndarray:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        with self._new:
            if self._frame is None:
                raise RuntimeError(f"{self}: no frame received yet ({self._error})")
            age_ms = (time.monotonic() - self._received) * 1000
            if age_ms > max_age_ms:
                raise TimeoutError(f"{self}: latest frame is {age_ms:.0f} ms old ({self._error})")
            return self._frame

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        if self._context is not None:
            self._context.term()
            self._context = None
