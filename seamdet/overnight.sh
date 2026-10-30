#!/usr/bin/env bash
# 야간 자동 진행(10-28, ~07:00): v2 생성 완료 대기 → v1 학습 정리 → v1+v2 시간 예산 학습 → 평가 보고서.
#   nohup bash seamdet/overnight.sh > logs/seamdet_overnight.log 2>&1 &
set -u
cd ~/project/IRC2026
PY=~/seamdet-venv/bin/python
DEADLINE=${DEADLINE:-06:20}          # 학습 끝낼 시각(이후 평가·보고서 ~30분)
OUT=outputs/seamdet
V1RUN=/home/ubuntu/PAI-Vision/runs/segment/outputs/seamdet/v1_s   # v1 은 Ultralytics 전역 runs_dir 로 들어감(이후 학습은 절대 경로)
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*"; }

# 1) v2 생성 완료 대기
until grep -q "완료" logs/seamdet_gen_v2.log 2>/dev/null; do
  if ! pgrep -f "seamdet.gen_dataset" >/dev/null; then
    log "v2 생성 프로세스가 '완료' 없이 끝남 — v1 데이터만으로 진행"; tail -5 logs/seamdet_gen_v2.log; break
  fi
  sleep 30
done
log "v2 생성: $(tail -1 logs/seamdet_gen_v2.log)"

# 2) v1 학습 정리(마지막으로 끝난 에포크의 last.pt 사용)
PID=$(pgrep -f "^/home/ubuntu/seamdet-venv/bin/python -m seamdet.train.*--name v1_s" | head -1)
if [ -n "$PID" ]; then
  log "v1 학습 중지 pid $PID (완료 에포크 $(tail -n +2 $V1RUN/results.csv | wc -l))"
  kill -INT "$PID"
  for _ in $(seq 60); do kill -0 "$PID" 2>/dev/null || break; sleep 2; done
  kill -0 "$PID" 2>/dev/null && kill "$PID"
  sleep 5
fi
mkdir -p $OUT && rm -rf $OUT/v1_s && cp -r $V1RUN $OUT/v1_s
log "v1 결과 → $OUT/v1_s ($(ls $OUT/v1_s/weights))"

# 3) v1 + v2 데이터 설정(검증·시험은 실물에 가까운 v2)
TRAIN="[v1/images/train, v2/images/train]"
grep -q "완료" logs/seamdet_gen_v2.log || TRAIN="[v1/images/train]"
VAL=v2/images/val; [ -d datasets/seamdet/v2/images/val ] && grep -q "완료" logs/seamdet_gen_v2.log || VAL=v1/images/val
printf "path: %s\ntrain: %s\nval: %s\nnames:\n  0: fillet\n  1: butt\n" "$(pwd)/datasets/seamdet" "$TRAIN" "$VAL" > datasets/seamdet/v12.yaml
cat datasets/seamdet/v12.yaml

# 4) 시간 예산 학습(v1 가중치에서 이어 학습)
NOW=$(date +%s); END=$(date -d "$DEADLINE" +%s); [ "$END" -le "$NOW" ] && END=$(date -d "tomorrow $DEADLINE" +%s)
HRS=$(python3 -c "print(round(max(0.5, ($END - $NOW) / 3600 - 0.05), 2))")
log "v1+v2 학습 시작: ${HRS} h (목표 $DEADLINE)"
$PY -m seamdet.train --data datasets/seamdet/v12.yaml --model $OUT/v1_s/weights/last.pt --time "$HRS" --name v12_s \
  > logs/seamdet_train_v12_s.log 2>&1
log "학습 종료 rc=$?: $(tr '\r' '\n' < logs/seamdet_train_v12_s.log | grep -E 'epochs completed|Traceback|Error' | tail -2)"

# 5) 평가 보고서(v2 시험·일반화, v1 시험·일반화) + v1(중간) 비교
W=$OUT/v12_s/weights/best.pt; [ -f "$W" ] || W=$OUT/v12_s/weights/last.pt
SETS="datasets/seamdet/v2:test datasets/seamdet/v2:test_holdout datasets/seamdet/v1:test datasets/seamdet/v1:test_holdout"
$PY -m seamdet.report --weights "$W" --sets $SETS --out $OUT/overnight_report.md \
  --note "v1+v2(합성 12,000장) 학습, v1 중간 가중치에서 이어 학습. v2 = 손목 카메라(보라색 그리퍼·토치) 50%·상단 20%·임의 30%." \
  > logs/seamdet_report.log 2>&1
log "보고서 rc=$?: $OUT/overnight_report.md"
$PY -m seamdet.report --weights $OUT/v1_s/weights/last.pt --sets datasets/seamdet/v2:test datasets/seamdet/v2:test_holdout \
  --out $OUT/v1_baseline_report.md --note "비교 기준: v1(임의 시점만) 중간 가중치" > logs/seamdet_report_v1.log 2>&1
log "v1 기준 보고서 rc=$?: $OUT/v1_baseline_report.md"
log "끝"
