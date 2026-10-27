@echo off
rem WeldBot server (Windows) -> http://127.0.0.1:8765
rem Uses conda env lerobot060 (LeRobot 0.6.0 + SO-102 plugin + requirements.txt) via PATH, no activation needed.
cd /d "%~dp0.."
set "ENV=%USERPROFILE%\miniconda3\envs\lerobot060"
set "PATH=%ENV%;%ENV%\Scripts;%ENV%\Library\bin;%PATH%"
rem Thor renders headless via EGL; Windows uses GLFW/WGL.
set MUJOCO_GL=glfw
set PYOPENGL_PLATFORM=nt
rem Small matrix ops: multithreaded BLAS/OMP only adds spin overhead (E18).
set OMP_NUM_THREADS=1
set OPENBLAS_NUM_THREADS=1
set MKL_NUM_THREADS=1
set PYTHONIOENCODING=utf-8
if "%PORT%"=="" set PORT=8765
python -m uvicorn weldbot.server:app --host 127.0.0.1 --port %PORT%
