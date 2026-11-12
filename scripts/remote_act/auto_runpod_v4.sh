#!/usr/bin/env bash
# 노트북에서 real_corner3_v4 → _cut / _mark 변환(3조각씩 동시) → 합치기 → RunPod 전송 → ACT 두 개 학습 시작 (11-12)
#   nohup bash scripts/remote_act/auto_runpod_v4.sh > logs/runpod/auto.out 2>&1 &
# 진행 기록: logs/runpod/auto.log. RunPod 접속은 .env.runpod(토큰은 출력하지 않음), 명령·업로드는 RP_HELPER(rp.py).
# 조각·합친 데이터는 프레임 수 검사를 통과해야 다음 단계로 간다(trim_episodes.check_frame_counts).
set -uo pipefail
cd "$(dirname "$0")/../.."
SRC=${SRC:-real_corner3_v4}
RANGES=${RANGES:-"0:25 25:50 50:74"}
RP=${RP_HELPER:?rp.py 경로}
PY=.venv/bin/python
TMP=${TMP_DIR:?전송용 tar 폴더}
mkdir -p logs/runpod "$TMP"
set -a; . ./.env.runpod; set +a
log() { echo "$(date '+%m-%d %H:%M:%S') $*" | tee -a logs/runpod/auto.log; }
fail() { log "실패: $*"; exit 1; }

log "변환 시작: $SRC → ${SRC}_cut / ${SRC}_mark, 조각 $RANGES"
pids=()
for r in $RANGES; do t=s$(printf %02d "${r%%:*}")
  $PY scripts/trim_episodes.py "$SRC" "${SRC}_cut_$t" --episodes "$r" > "logs/runpod/trim_cut_$t.log" 2>&1 & pids+=($!)
  $PY scripts/trim_episodes.py "$SRC" "${SRC}_mark_$t" --episodes "$r" --seam-marker > "logs/runpod/trim_mark_$t.log" 2>&1 & pids+=($!)
done
bad=0; for p in "${pids[@]}"; do wait "$p" || bad=1; done
[[ $bad == 0 ]] || fail "조각 변환 — logs/runpod/trim_*_s*.log 마지막 줄 확인"
log "조각 변환 완료 (프레임 수 검사 통과)"

for v in cut mark; do
  shards=$(cd datasets && ls -d "${SRC}_${v}"_s?? | sort | tr '\n' ' ')
  $PY scripts/remote_act/merge_trim_shards.py "${SRC}_$v" $shards > "logs/runpod/merge_$v.log" 2>&1 || fail "합치기 $v — logs/runpod/merge_$v.log"
  log "$(grep -a '완료' "logs/runpod/merge_$v.log" | tail -n 1)"
  (cd datasets && rm -rf $shards)
done

for v in cut mark; do
  name=${SRC}_$v
  tar -cf "$TMP/$name.tar" -C datasets "$name" || fail "tar $name"
  sum=$(sha256sum "$TMP/$name.tar" | cut -c1-64)
  log "전송 시작: $name ($(du -m "$TMP/$name.tar" | cut -f1) MB)"
  $PY "$RP" put "$TMP/$name.tar" "root/irc2026_act/$name.tar" --chunk-mb 32 >> logs/runpod/upload.log 2>&1 || fail "전송 $name"
  out=$($PY "$RP" run "cd /root/irc2026_act && test \"\$(sha256sum $name.tar | cut -c1-64)\" = $sum && rm -rf datasets/$name && tar -xf $name.tar -C datasets && rm $name.tar && echo EXTRACTED_OK" --timeout 300)
  [[ $out == *EXTRACTED_OK* ]] || fail "RunPod 압축 풀기/해시 $name: $out"
  rm -f "$TMP/$name.tar"
  log "전송 완료: $name (해시 일치)"
done

for v in cut mark; do
  n=act_${SRC}_${v}_100k
  $PY "$RP" run "cd /root/irc2026_act && NAME=$n DATASET=${SRC}_$v setsid nohup bash run_act_runpod.sh > /dev/null 2>&1 < /dev/null & echo started" --timeout 30 > /dev/null
  log "학습 시작 요청: $n"
done
sleep 240
for v in cut mark; do
  n=act_${SRC}_${v}_100k
  line=$($PY "$RP" run "tail -c 3000 /root/irc2026_act/outputs/$n.log | tr '\r' '\n' | grep -aE 'step/s|Error|Traceback' | tail -n 1" --timeout 30)
  log "$n: $(echo "$line" | tr -d '\n' | tail -c 200)"
done
log "끝 (학습은 RunPod에서 계속)"
