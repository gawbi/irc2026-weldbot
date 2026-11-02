"""Linux 64-bit single-plane MJPEG capture with driver sequence/timestamps.

Continuously dequeues, keeps the newest ready buffer, then requeues all buffers.
ABI verified against linux/videodev2.h on this host. No OpenCV hidden capture queue.
Timestamp semantics: https://docs.kernel.org/userspace-api/media/v4l/buffer.html
"""
import errno
import fcntl
import mmap
import os
import select
import struct
import time


def ioctl_code(direction, number, size):
    return (direction << 30) | (size << 16) | (ord('V') << 8) | number


def buffer(index=0):
    b = bytearray(88)
    struct.pack_into('=II', b, 0, index, 1)  # VIDEO_CAPTURE
    struct.pack_into('=I', b, 60, 1)         # MEMORY_MMAP
    return b


class CorruptFrame(RuntimeError):
    """One unusable frame on a stream that is otherwise still running."""


class MjpegCapture:
    def __init__(self, device, width, height, fps):
        if struct.calcsize('P') != 8:
            raise RuntimeError('V4L2 capture requires a 64-bit Linux ABI')
        self.fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        self.maps = []
        self.streaming = False
        self.drained = 0
        try:
            fmt = bytearray(208)
            struct.pack_into('=I', fmt, 0, 1)
            struct.pack_into('=II4sI', fmt, 8, width, height, b'MJPG', 0)
            fcntl.ioctl(self.fd, ioctl_code(3, 5, 208), fmt)
            self.width, self.height, fourcc = struct.unpack_from('=II4s', fmt, 8)
            if fourcc != b'MJPG':
                raise RuntimeError(f'Camera did not accept MJPEG: {fourcc!r}')
            parm = bytearray(204)
            struct.pack_into('=I', parm, 0, 1)
            struct.pack_into('=II', parm, 12, 1, int(fps))
            fcntl.ioctl(self.fd, ioctl_code(3, 22, 204), parm)  # S_PARM
            num, den = struct.unpack_from('=II', parm, 12)
            self.negotiated_fps = den / num if num else None
            req = bytearray(20)
            struct.pack_into('=III', req, 0, 2, 1, 1)
            fcntl.ioctl(self.fd, ioctl_code(3, 8, 20), req)
            self.buffer_count = struct.unpack_from('=I', req)[0]
            if not 1 <= self.buffer_count <= 32:
                raise RuntimeError('Unexpected V4L2 buffer count')
            for i in range(self.buffer_count):
                b = buffer(i)
                fcntl.ioctl(self.fd, ioctl_code(3, 9, 88), b)
                offset = struct.unpack_from('=I', b, 64)[0]
                length = struct.unpack_from('=I', b, 72)[0]
                self.maps.append(mmap.mmap(self.fd, length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=offset))
                fcntl.ioctl(self.fd, ioctl_code(3, 15, 88), buffer(i))
            fcntl.ioctl(self.fd, ioctl_code(1, 18, 4), struct.pack('=I', 1))
            self.streaming = True
        except BaseException:
            self.close()
            raise

    def read_latest(self, timeout=1.0):
        if not select.select([self.fd], [], [], timeout)[0]:
            raise TimeoutError('V4L2 frame timeout')
        ready = []
        try:
            # Hold dequeued buffers until draining finishes so this loop is bounded.
            for _ in range(self.buffer_count):
                b = buffer()
                try:
                    fcntl.ioctl(self.fd, ioctl_code(3, 17, 88), b)
                except OSError as exc:
                    if exc.errno == errno.EAGAIN:
                        break
                    raise
                ready.append(b)
            valid = [b for b in ready if not struct.unpack_from('=I', b, 12)[0] & 0x40]
            if not valid:
                raise CorruptFrame('No valid V4L2 frame')
            b = valid[-1]
            index, _, used, flags = struct.unpack_from('=IIII', b)
            sec, usec = struct.unpack_from('=qq', b, 24)
            stamp_ns = sec * 1_000_000_000 + usec * 1000
            received_ns = time.monotonic_ns()
            verified = flags & 0xe000 == 0x2000 and 0 < stamp_ns <= received_ns
            self.drained += len(ready) - 1
            return bytes(self.maps[index][:used]), {
                'driver_sequence': struct.unpack_from('=I', b, 56)[0],
                'capture_mono_ns': stamp_ns if verified else None,
                'received_mono_ns': received_ns,
                'timestamp_verified': verified,
                'timestamp_source': 'start_of_exposure' if flags & 0x70000 == 0x10000 else 'end_of_frame',
                'driver_flags': flags, 'driver_buffers': self.buffer_count,
                'driver_drained_total': self.drained, 'negotiated_fps': self.negotiated_fps,
            }
        finally:
            for b in ready:
                fcntl.ioctl(self.fd, ioctl_code(3, 15, 88), buffer(struct.unpack_from('=I', b)[0]))

    def close(self):
        if self.streaming:
            try:
                fcntl.ioctl(self.fd, ioctl_code(1, 19, 4), struct.pack('=I', 1))
            except OSError:
                pass
            self.streaming = False
        for item in self.maps:
            item.close()
        self.maps = []
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
