#!/usr/bin/env bash
# OMEN 2호: T자 v4 '자리 하나 통째로 빼기(LPO)' 실험 학습 두 개를 차례로 (11-13). HF 에는 안 올린다(실험용).
#   cd ~/irc2026_act && (setsid nohup bash queue_omen_tplate_lpo.sh > /dev/null 2>&1 < /dev/null &)
# 1) 표시(mark) 2) 자름(cut) — 같은 분할(splits/real_tplate_v4.json 의 lpo), 영상 변형 켬, batch 4, 100k.
# 체크포인트마다 val_watch.py 가 CPU 로 '본 자리 검증(val_seen)'과 '안 본 자리(val_unseen)' 오차를 <run>/val.jsonl 에 적는다.
cd "$(dirname "$0")"
export ENV=$HOME/irc2026_act/.venv OUTS=$HOME/irc2026_act/outputs DATA=$HOME/irc2026_act/datasets BATCH=4
export UPLOAD=0 AUG=1 VAL_SPLIT=splits/real_tplate_v4.json VAL_NAME=lpo VAL_PARTS=val_seen,val_unseen VAL_DEVICE=cpu
for v in ${VARIANTS:-mark cut}; do
  NAME=act_real_tplate_v4_${v}_lpo_100k DATASET=real_tplate_v4_$v bash run_act_3090.sh
done
