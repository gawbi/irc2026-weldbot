#!/usr/bin/env bash
# 이 노트북(RTX 5070 Laptop 8 GB)에서 ACT 학습: 검증 에피소드 제외 + 영상 변형 + 무작위 조명 변형(LightField, 11-13).
#   bash scripts/train_lightfield_local.sh            # 코너 v4 표시 데이터, 100k, 백그라운드로 시작(이미 하던 게 있으면 이어서)
#   bash scripts/train_lightfield_local.sh stop       # 멈춤(다시 시작하면 마지막 체크포인트에서 이어 감)
#   bash scripts/train_lightfield_local.sh status
#   NAME=... DATASET=real_tplate_v4_mark SPLIT=config/splits/real_tplate_v4.json bash scripts/train_lightfield_local.sh
# 설정은 원격 학습(scripts/remote_act/run_act_3090.sh, OMEN 2호 batch 4)과 같다: chunk 100, n_action_steps 100, seed 1000.
# 다른 점: 변형 목록에 LightField 추가(aug_lightfield.json) → scripts/train_act_lightfield.py 로 실행.
# 노트북이 학습 중 꺼진 적이 있어서(11-11 세 번):
#   - 1,000 스텝마다 저장. 디스크를 아끼려고 KEEP(10,000)의 배수가 아닌 옛 체크포인트는 지우고, 남긴 것도 최근 2개 외에는
#     training_state(이어 학습용 394 MB)를 지운다.
#   - 학습이 오류로 죽으면(GPU 메모리 부족 등) 1분 뒤 마지막 체크포인트에서 스스로 이어 간다(최대 5번).
#     노트북 자체가 꺼졌으면 다시 켠 뒤 이 스크립트를 한 번 더 실행.
#   - 온도 감시: CPU 가 HOT_CPU(°C) 또는 GPU 가 HOT_GPU 를 넘으면 학습을 잠시 세우고(SIGSTOP), 식으면 다시 돌린다.
#   - 팬 최대는 sudo 가 필요해 여기서 못 켠다: sudo sh -c 'echo 0 > /sys/class/hwmon/hwmon7/pwm1_enable'  (hp, 0 = 최대, 2 = 자동)
# 실물 실행(정책 추론)과 GPU 를 같이 쓴다 — 로봇을 돌릴 때는 stop 으로 멈췄다가 끝나고 다시 시작.
# 로그: outputs/<NAME>.log (학습), outputs/<NAME>_watch.log (시작·종료·온도·정리).
set -euo pipefail
cd "$(dirname "$0")/.."
NAME=${NAME:-act_real_corner3_v4_mark_lightfield_100k}
DATASET=${DATASET:-real_corner3_v4_mark}
SPLIT=${SPLIT:-config/splits/real_corner3_v4.json}; VAL_NAME=${VAL_NAME:-pos1}
STEPS=${STEPS:-100000}; SAVE=${SAVE:-1000}; KEEP=${KEEP:-10000}
BATCH=${BATCH:-4}; WORKERS=${WORKERS:-8}
AUG=${AUG:-scripts/remote_act/aug_lightfield.json}
HOT_CPU=${HOT_CPU:-95}; HOT_GPU=${HOT_GPU:-86}; COOL_CPU=${COOL_CPU:-80}; COOL_GPU=${COOL_GPU:-72}
TICK=${TICK:-10}; PRUNE_EVERY=${PRUNE_EVERY:-12}; NOTE_EVERY=${NOTE_EVERY:-60}   # 감시 주기(초), 정리·기록은 몇 번째마다
PY=.venv/bin/python
OUT=outputs/$NAME
LOG=outputs/$NAME.log; WATCH=outputs/${NAME}_watch.log
PIDF=outputs/$NAME.pid; SUPF=outputs/$NAME.sup.pid; STOPF=outputs/$NAME.stop
LAST=$OUT/checkpoints/last/pretrained_model/train_config.json
note() { echo "$(date '+%m-%d %H:%M:%S') $*" >> "$WATCH"; }
alive() { [[ -f $1 ]] && kill -0 "$(cat "$1")" 2>/dev/null; }
last_step() { ls "$OUT/checkpoints" 2>/dev/null | grep -E '^[0-9]{6}$' | sort | tail -1; }

watch_loop() {  # 온도 감시 + 체크포인트 정리. 감독 프로세스($SUPF)가 살아 있는 동안, 그때그때의 학습 pid($PIDF)를 본다.
  # 11-13: 처음 판에서는 set -e + pipefail 때문에 CPU 온도 센서를 찾는 줄에서 이 함수가 시작하자마자 죽었다
  #        (정리가 안 돼 디스크가 99% 까지 참). 그래서 여기서는 set +e 로 돌고, 시작과 끝을 로그에 남긴다.
  set +e +o pipefail
  local paused=0 n=0 cpu gpu k10="" h train steps total i s
  [[ $OUT == outputs/?* ]] || { note "감시 시작 실패: OUT=$OUT"; return 1; }
  for h in /sys/class/hwmon/hwmon*; do
    if [[ $(cat "$h/name" 2>/dev/null) == k10temp ]]; then k10=$h/temp1_input; break; fi
  done
  note "감시 시작 (남김 간격 $KEEP, 세움 CPU ${HOT_CPU}C·GPU ${HOT_GPU}C, CPU 센서 ${k10:-없음})"
  trap 'note "감시 끝"' EXIT
  while alive "$SUPF"; do
    train=$(cat "$PIDF" 2>/dev/null)
    cpu=$(( $(cat "$k10" 2>/dev/null || echo 0) / 1000 ))
    gpu=$(nvidia-smi --query-gpu=temperature.gpu --format=csv,noheader 2>/dev/null | head -1); gpu=${gpu:-0}
    if [[ -n $train ]] && kill -0 "$train" 2>/dev/null; then
      if [[ $paused == 0 ]] && { (( cpu >= HOT_CPU )) || (( gpu >= HOT_GPU )); }; then
        kill -STOP -- "-$train" 2>/dev/null; paused=1; note "뜨거움 CPU ${cpu}C GPU ${gpu}C → 학습 잠시 세움"
      elif [[ $paused == 1 ]] && (( cpu <= COOL_CPU )) && (( gpu <= COOL_GPU )); then
        kill -CONT -- "-$train" 2>/dev/null; paused=0; note "식음 CPU ${cpu}C GPU ${gpu}C → 학습 다시 돌림"
      fi
    else
      paused=0
    fi
    n=$((n + 1))
    if (( n % PRUNE_EVERY == 0 )) && [[ -d $OUT/checkpoints ]]; then
      mapfile -t steps < <(ls "$OUT/checkpoints" | grep -E '^[0-9]{6}$' | sort)
      total=${#steps[@]}
      for i in "${!steps[@]}"; do
        s=${steps[$i]}
        (( i >= total - 2 )) && continue
        [[ $s =~ ^[0-9]{6}$ ]] || continue
        if (( 10#$s % KEEP != 0 )); then rm -rf "$OUT/checkpoints/$s"; else rm -rf "$OUT/checkpoints/$s/training_state"; fi
      done
    fi
    if (( n % NOTE_EVERY == 0 )); then note "CPU ${cpu}C GPU ${gpu}C, 마지막 저장 $(last_step), 디스크 여유 $(df -h --output=avail . | tail -1 | tr -d ' ')"; fi
    sleep "$TICK"
  done
}

supervise() {
  local tries=0 code train
  while :; do
    if [[ -f $LAST ]]; then
      args=(--config_path="$LAST" --resume=true); note "이어 학습 시작 (마지막 저장 $(last_step))"
    else
      rm -rf "$OUT"   # 첫 저장 전에 죽은 흔적(lerobot 은 폴더가 있으면 새로 시작하지 않는다)
      args=("${FRESH[@]}"); note "새 학습 시작 (batch $BATCH, steps $STEPS, save $SAVE, 변형 $AUG)"
    fi
    setsid "$PY" scripts/train_act_lightfield.py "${args[@]}" >> "$LOG" 2>&1 < /dev/null &
    train=$!; echo "$train" > "$PIDF"
    code=0; wait "$train" || code=$?
    note "학습 프로세스 종료 코드 $code (마지막 저장 $(last_step))"
    [[ $code == 0 ]] && { note "끝"; break; }
    [[ -f $STOPF ]] && { note "stop 요청으로 멈춤"; break; }
    tries=$((tries + 1)); (( tries > 5 )) && { note "5번 다시 시도했지만 계속 죽음 — 멈춤. $LOG 끝을 볼 것"; break; }
    sleep 60
  done
  rm -f "$PIDF" "$SUPF" "$STOPF"
}

case ${1:-start} in
  stop)
    touch "$STOPF"
    alive "$PIDF" && kill -TERM -- "-$(cat "$PIDF")" 2>/dev/null || true
    echo "멈춤 요청: $NAME (마지막 저장 $(last_step))"; exit 0 ;;
  status)
    if alive "$PIDF"; then echo "도는 중: pid $(cat "$PIDF"), 마지막 저장 $(last_step)"; else echo "안 돎, 마지막 저장 $(last_step)"; fi
    pgrep -f "train_lightfield_local.sh _watch" > /dev/null && echo "감시(온도·정리) 도는 중" || echo "감시(온도·정리) 안 돎 — 붙이기: setsid nohup bash $0 _watch &"
    tail -c 600 "$LOG" 2>/dev/null | tr '\r' '\n' | grep -E "step:|Training:" | tail -1 | cut -c1-200
    tail -4 "$WATCH" 2>/dev/null; exit 0 ;;
  _watch) watch_loop; exit 0 ;;   # 감시만 다시 붙이기(학습은 안 건드림): setsid nohup bash "$0" _watch &
  start|_supervise) ;;
  *) echo "쓰는 법: $0 [start|stop|status]" >&2; exit 2 ;;
esac

if [[ ${1:-start} == start ]]; then
  if alive "$SUPF" || alive "$PIDF"; then echo "이미 돌고 있음: $NAME" >&2; exit 1; fi
  rm -f "$STOPF"
fi
EPISODES=$($PY scripts/remote_act/eval_offline.py --dataset-root "datasets/$DATASET" --split "$SPLIT" \
           --name "$VAL_NAME" --part train --print-episodes | tail -1)
[[ $EPISODES == \[*\] ]] || { echo "학습 에피소드 목록을 못 구함: $EPISODES" >&2; exit 1; }
FRESH=(--dataset.repo_id="danny1002/$DATASET" --dataset.root="datasets/$DATASET" --dataset.video_backend=pyav
       --dataset.episodes="$EPISODES"
       --policy.type=act --policy.device=cuda --policy.push_to_hub=false
       --policy.chunk_size=100 --policy.n_action_steps=100
       --batch_size="$BATCH" --steps="$STEPS" --save_freq="$SAVE" --num_workers="$WORKERS" --seed=1000 --log_freq=100
       --output_dir="$OUT" --job_name="$NAME" --wandb.enable=false
       --dataset.image_transforms.enable=true --dataset.image_transforms.max_num_transforms=2
       --dataset.image_transforms.random_order=true
       --dataset.image_transforms.tfs="$(tr -d '\n' < "$AUG")")

if [[ ${1:-start} == _supervise ]]; then supervise; exit 0; fi

FAN=$(cat /sys/class/hwmon/hwmon*/pwm1_enable 2>/dev/null | head -1 || true)
[[ $FAN == 0 ]] || echo "주의: 팬이 최대가 아님(pwm1_enable=$FAN). 권장: sudo sh -c 'echo 0 > /sys/class/hwmon/hwmon7/pwm1_enable'"

export NAME DATASET SPLIT VAL_NAME STEPS SAVE KEEP BATCH WORKERS AUG HOT_CPU HOT_GPU COOL_CPU COOL_GPU TICK PRUNE_EVERY NOTE_EVERY
setsid nohup bash "$0" _supervise > /dev/null 2>&1 < /dev/null &
echo $! > "$SUPF"
setsid nohup bash "$0" _watch > /dev/null 2>&1 < /dev/null &
echo "시작: $NAME"
echo "  학습 로그: $LOG"
echo "  시작·종료·온도 로그: $WATCH"
