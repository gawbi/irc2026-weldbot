#!/usr/bin/env bash
# 용접 실행 한 번에: 서비스 켜기 → 시작 자세(판 판정) → ACT 실행(판 판정, 실행 전체 이동평균) (11-12)
#   bash scripts/weld_run.sh                      # 120초, MA 10스텝
#   bash scripts/weld_run.sh --seconds 40         # 뒤에 붙인 옵션은 rollout_lerobot.py 로 그대로 감
#   bash scripts/weld_run.sh --smooth ema --smooth-tau 0.15
#   bash scripts/weld_run.sh --smooth off         # 필터 없이 비교
#   bash scripts/weld_run.sh --smooth-scope laser # 레이저 켜진 동안만 거름
#   NO_HOME=1 bash scripts/weld_run.sh            # 시작 자세 이동(arm_home) 건너뜀
# 손 감시 인터록은 항상 켜짐(rollout_lerobot.py 가 손이 빠질 때까지 기다리고, 손이 보이면 정지 후 복귀).
# 정지: Ctrl+C. 기록: outputs/rollouts/<시각>/ (summary.json 의 smooth 에 필터 설정·최대 차이).
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python

up() {  # 이미 돌고 있으면 그대로 둔다(run_seam_yolo.sh 는 부르면 재시작하므로 꺼져 있을 때만)
  systemctl --user is-active --quiet "$1" || bash "scripts/$2" > /dev/null
}
echo "[1/3] 카메라 · 손 감시 · 용접선 YOLO · GUI(8780·8790)"
up wang-cameras run_camera_publisher.sh
up wang-hand-guard run_hand_guard.sh
up weldbot-seam-yolo run_seam_yolo.sh
up weldbot-lerobot-gui run_lerobot_gui.sh
up weldbot-monitor-gui run_monitor_gui.sh
echo "      관제 화면: http://127.0.0.1:8790"

if [[ ${NO_HOME:-0} != 1 ]]; then
  echo "[2/3] 판 판정 → 그 판 정책의 시작 자세로 (15°/s)"
  $PY scripts/arm_home.py --auto-plate
else
  echo "[2/3] 시작 자세 이동 건너뜀 (NO_HOME=1)"
fi

echo "[3/3] ACT 실행"
exec $PY scripts/rollout_lerobot.py --auto-plate --seconds 120 --smooth ma --smooth-window 10 --smooth-scope all --max-start-gap 90 "$@"
