"""WeldBot — 7축 SO-ARM101 자율 용접 로봇 (IRC 2026)."""
import os

# 헤드리스 렌더링: mujoco import 전에 지정해야 함 (Thor 는 EGL 기본 디스플레이 사용, render.py 참고)
# Windows 의 MuJoCo 는 EGL 을 지원하지 않음 → GLFW/WGL
os.environ.setdefault("MUJOCO_GL", "glfw" if os.name == "nt" else "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "nt" if os.name == "nt" else "egl")

# numpy(OpenBLAS) 스레드 폭주 방지: 50 Hz 루프의 작은 행렬 연산마다 BLAS 스레드가 깨어나 CPU 400%+ 소모(E18).
# numpy 가 아직 import 되지 않았을 때만 효과. torch 학습 스크립트는 weldbot 을 import 하지 않음.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
