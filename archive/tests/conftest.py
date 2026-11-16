import os

# 시험 서버가 실제로 돌고 있는 텔레옵 브리지(scripts/teleop_bridge.py, 기본 :5557)의 방송을 받지 않게
os.environ.setdefault("WELDBOT_TELEOP_ZMQ", "tcp://127.0.0.1:59999")
