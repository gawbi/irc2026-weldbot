#!/usr/bin/env bash
# 학습 하나를 멈춘다(체크포인트·로그는 그대로 둠):  OUTS=<결과 폴더> bash stop_run.sh <NAME>
# 대기열(queue_*.sh) → run_act_3090.sh → lerobot-train → 업로더·검증 감시 순서로, 이 NAME 것만 끈다.
# 주의(11-13): ssh 한 줄에 `pkill -f run_act_3090.sh` 와 `bash run_act_3090.sh` 를 같이 쓰면 pkill 이 그 ssh 셸 자신을
# 죽인다(명령줄에 같은 글자가 있어서). 그래서 멈춤은 이 파일로, 다시 시작은 다른 ssh 호출로 한다.
NAME=${1:?NAME}; OUTS=${OUTS:-/data/danny/outputs/irc2026}
stop() { for p in $(pgrep -f -- "$1"); do [[ $p != $$ && $p != $PPID ]] && kill "$p" 2>/dev/null; done; }
stop "queue_[a-z_]*\.sh"
stop "run_act_3090\.sh"
sleep 0.5
stop "--job_name=$NAME( |\$)"
stop "upload_ckpts_hf\.py --run $OUTS/$NAME( |\$)"
stop "val_watch\.py --run $OUTS/$NAME( |\$)"
stop "eval_offline\.py .*$OUTS/$NAME/"
for _ in $(seq 20); do pgrep -f -- "--job_name=$NAME( |\$)" > /dev/null || break; sleep 0.5; done
left=$(pgrep -fc -- "--job_name=$NAME( |\$)")
echo "$NAME 멈춤: 남은 학습 프로세스 $left, 다른 run 스크립트 $(pgrep -fc 'run_act_3090\.sh')"
