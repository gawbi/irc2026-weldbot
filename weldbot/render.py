"""헤드리스 MuJoCo 렌더링 (Jetson Thor).

Thor 의 NVIDIA EGL 은 PLATFORM_DEVICE 디스플레이 생성이 실패하지만
eglGetDisplay(EGL_DEFAULT_DISPLAY) 는 정상(EGL 1.5)이다. MuJoCo egl 모듈이
장치 디스플레이만 시도하므로, 기본 디스플레이를 미리 주입한다.
"""
from __future__ import annotations

import os
import threading

os.environ.setdefault("MUJOCO_GL", "glfw" if os.name == "nt" else "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "nt" if os.name == "nt" else "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

_lock = threading.Lock()
_patched = False


def _patch_egl():
    global _patched
    if _patched or os.environ.get("MUJOCO_GL") != "egl":
        return
    from OpenGL import EGL
    import mujoco.egl as megl
    if megl.EGL_DISPLAY is None:
        dpy = EGL.eglGetDisplay(EGL.EGL_DEFAULT_DISPLAY)
        EGL.eglInitialize(dpy, None, None)
        megl.EGL_DISPLAY = dpy
    _patched = True


_gl_pool = None
_gl_pool_lock = threading.Lock()


def _on_gl(fn, *args):
    """GLFW(WGL) 의 숨은 창(GL 컨텍스트)은 만든 스레드 소유라 그 스레드가 끝나면 창도 사라진다. FastAPI 스레드 풀은
    쉬는 스레드를 정리하므로, 그 뒤 렌더는 'WGL: Failed to make context current: 핸들이 잘못되었습니다' 와 함께
    쓰레기 영상을 낸다. 그래서 GLFW 에서는 생성·렌더·해제를 계속 살아 있는 전용 스레드 하나에서 한다(EGL 은 그대로)."""
    global _gl_pool
    if os.environ.get("MUJOCO_GL") != "glfw" or threading.current_thread().name.startswith("weldbot-gl"):
        return fn(*args)
    with _gl_pool_lock:
        if _gl_pool is None:
            from concurrent.futures import ThreadPoolExecutor
            _gl_pool = ThreadPoolExecutor(1, thread_name_prefix="weldbot-gl")
    return _gl_pool.submit(fn, *args).result()


class CamRenderer:
    """카메라 이름으로 RGB 이미지를 뽑는다. 어느 스레드에서 불러도 GL 작업은 _on_gl 로 한 스레드에 모인다."""

    def __init__(self, model: mujoco.MjModel, width=640, height=480):
        with _lock:
            _patch_egl()
            self.r = _on_gl(mujoco.Renderer, model, height, width)
        self.m = model

    def render(self, data: mujoco.MjData, camera: str, extra_points=None, point_rgba=(1, 0.5, 0.1, 1),
               point_size=0.0016) -> np.ndarray:
        return _on_gl(self._render, data, camera, extra_points, point_rgba, point_size)

    def _render(self, data, camera, extra_points, point_rgba, point_size):
        self.r.update_scene(data, camera)
        if extra_points is not None and len(extra_points):
            scn = self.r.scene
            for p in extra_points:
                if scn.ngeom >= scn.maxgeom:
                    break
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                    np.array([point_size, 0, 0]), np.asarray(p, float), np.eye(3).ravel(),
                                    np.asarray(point_rgba, np.float32))
                scn.ngeom += 1
        return self.r.render().copy()

    def close(self):
        if getattr(self, "r", None) is not None:
            r, self.r = self.r, None
            _on_gl(r.close)

    def __del__(self):          # self.cam = None 으로 버려질 때도 창은 만든 GL 스레드에서 닫는다
        try:
            self.close()
        except Exception:
            pass


def camera_matrices(model: mujoco.MjModel, data: mujoco.MjData, camera: str, width: int, height: int):
    """핀홀 내부(K)·외부(카메라→월드 R, t) 행렬. MuJoCo 카메라는 -z 를 바라보고 +y 가 위."""
    cid = model.camera(camera).id
    fovy = np.deg2rad(model.cam_fovy[cid])
    f = 0.5 * height / np.tan(fovy / 2)
    K = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]])
    R = data.cam_xmat[cid].reshape(3, 3).copy()
    t = data.cam_xpos[cid].copy()
    return K, R, t


def pixel_to_plane(u, v, K, R, t, z_plane):
    """픽셀 → 월드 평면 z=z_plane 위의 점(광선-평면 교차)."""
    x = (u - K[0, 2]) / K[0, 0]
    y = (v - K[1, 2]) / K[1, 1]
    d_cam = np.array([x, -y, -1.0])          # OpenCV(아래+) → MuJoCo 카메라(위+, -z 전방)
    d = R @ d_cam
    s = (z_plane - t[2]) / d[2]
    return t + s * d
