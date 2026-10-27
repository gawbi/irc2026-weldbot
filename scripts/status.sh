#!/usr/bin/env bash
# 백그라운드 작업 한눈에 보기(tmux 'weldbot' 세션 status 창에서 watch 로 갱신)
cd "$(dirname "$0")/.."
echo "== $(date '+%m-%d %H:%M:%S')  작업 상태 =="
for p in e77_pipeline e79_pipeline gen_demos_multi lerobot-train "uvicorn weldbot" llama-server openclaw-gateway; do
  n=$(pgrep -fc "$p"); printf "  %-18s %s\n" "$p" "$([ "$n" -gt 0 ] && echo 실행중 || echo -)"
done
G=$(ls datasets/raw_multi_dr/ep_*.npz 2>/dev/null | wc -l); echo "  E79 시범 생성 $G/480"
T=$(ls -t experiments/E7*_train_*.log 2>/dev/null | head -1)
[ -n "$T" ] && echo "  학습 $(basename $T): $(tail -c 3000 $T | tr '\r' '\n' | grep 'Training:' | tail -1 | grep -o '[0-9]*%\|[0-9]*/[0-9]* \[[^]]*\]' | tr '\n' ' ')"
for f in experiments/E77_pipeline.txt experiments/E79_pipeline.txt; do
  [ -f $f ] && { echo; echo "== $(basename $f) (최근 6줄) =="; tail -6 $f | cut -c1-200; }
done
echo; nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader 2>/dev/null | sed 's/^/  GPU /'
