"""V4L2 picture controls for the USB cameras: brightness in 10 steps down from the default (11-12).

Both cameras (top YHTek, wrist 200901010001) report Brightness -64..64, default 0, with auto
exposure on. Step k (0..10) sets Brightness = -round(6.4 k): 0 = default, 10 = -64 (the minimum).
The step is stored as "brightness_step" in config/camera_sources.json; weldbot/live_cameras.py
applies it every time it opens a camera (the driver resets controls on replug or reboot), and
scripts/camera_brightness.py changes it live.
"""
import fcntl
import os
import struct

BRIGHTNESS = 0x980900          # V4L2_CID_BRIGHTNESS
STEPS = 10
RANGE = 64                     # 0 .. -64 split into STEPS
ROLES = ("top", "wrist")


def _ioctl(number, size):
    return (3 << 30) | (size << 16) | (ord("V") << 8) | number


VIDIOC_G_CTRL, VIDIOC_S_CTRL, VIDIOC_QUERYCTRL = _ioctl(27, 8), _ioctl(28, 8), _ioctl(36, 68)


def brightness_for(step):
    step = max(0, min(STEPS, int(step)))
    return -round(RANGE * step / STEPS)


def _open(device):
    return os.open(device, os.O_RDWR | os.O_NONBLOCK)


def query(device, cid=BRIGHTNESS):
    """(min, max, default) of a control."""
    fd = _open(device)
    try:
        b = bytearray(68)
        struct.pack_into("=I", b, 0, cid)
        fcntl.ioctl(fd, VIDIOC_QUERYCTRL, b)
        lo, hi, _, default = struct.unpack_from("=iiii", b, 40)
        return lo, hi, default
    finally:
        os.close(fd)


def get(device, cid=BRIGHTNESS):
    fd = _open(device)
    try:
        b = bytearray(8)
        struct.pack_into("=I", b, 0, cid)
        fcntl.ioctl(fd, VIDIOC_G_CTRL, b)
        return struct.unpack_from("=i", b, 4)[0]
    finally:
        os.close(fd)


def set(device, value, cid=BRIGHTNESS):  # noqa: A001 - mirrors V4L2 S_CTRL
    lo, hi, _ = query(device, cid)
    value = max(lo, min(hi, int(value)))
    fd = _open(device)
    try:
        fcntl.ioctl(fd, VIDIOC_S_CTRL, struct.pack("=Ii", cid, value))
    finally:
        os.close(fd)
    return value


def apply_brightness(device, step):
    """Set the brightness for `step` on one camera; returns the value set."""
    return set(device, brightness_for(step))
