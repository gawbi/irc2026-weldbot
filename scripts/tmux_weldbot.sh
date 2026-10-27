#!/usr/bin/env bash
# tmux 'weldbot' 세션: SSH·VSCode 를 닫아도 남는 작업·모니터 창. 다시 붙기: tmux attach -t weldbot
#   창 0 status  : 전체 상태(10 s 갱신)     창 1 e77 / 2 e79 : 파이프라인 로그
#   창 3 train   : 현재 학습 로그 진행률      창 4 shell      : 새 작업은 여기서(세션 안에서 실행 → 끊겨도 계속)
cd "$(dirname "$0")/.."
S=weldbot
tmux has-session -t $S 2>/dev/null && { echo "이미 있음: tmux attach -t $S"; exit 0; }
tmux new-session -d -s $S -n status -c "$PWD" "watch -t -n 10 scripts/status.sh"
tmux new-window -t $S -n e77 -c "$PWD" "tail -n 30 -F experiments/E77_pipeline.txt"
tmux new-window -t $S -n e79 -c "$PWD" "tail -n 30 -F experiments/E79_pipeline.txt"
tmux new-window -t $S -n train -c "$PWD" \
  "while true; do clear; T=\$(ls -t experiments/E7*_train_*.log | head -1); echo \$T; tail -c 4000 \$T | tr '\r' '\n' | grep -v '^\s*\$' | tail -8 | cut -c1-160; sleep 15; done"
tmux new-window -t $S -n shell -c "$PWD"
tmux select-window -t $S:status
echo "만듦: tmux attach -t $S   (나가기 Ctrl-b d, 창 이동 Ctrl-b 0~4)"
