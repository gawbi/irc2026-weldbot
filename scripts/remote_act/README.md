# ACT 원격 학습 + 체크포인트 HF 업로드 (tailscale)

| 컴퓨터 | 접속 | GPU | 환경(ENV) | OUTS / DATA | batch |
|---|---|---|---|---|---|
| 3090 Ti | `danny@100.93.33.92` | RTX 3090 Ti 24 GB | `/data/danny/envs/lerobot060` | `/data/danny/outputs/irc2026` / `/data/danny/datasets/irc2026` (기본값) | 8 |
| OMEN 2호 | `ubuntu@100.77.131.80`(키 로그인) | RTX 5070 Laptop 8 GB | `~/irc2026_act/.venv`(uv, Python 3.12, torch 2.11+cu130, `lerobot[dataset,training]==0.6.0`) | `~/irc2026_act/outputs` / `~/irc2026_act/datasets` | 4 (8은 메모리 부족, 4 = 5.9 GB) |

OMEN 2호는 노트북이라 학습 전 팬 최대: `sudo sh -c 'echo 0 > /sys/class/hwmon/hwmon5/pwm1_enable'`(재부팅하면 자동으로 돌아감).

- 환경: `/data/danny/envs/lerobot060`(lerobot 0.6.0, torch 2.11+cu130)을 그대로 쓴다. 설치는 안 함.
- 데이터: 노트북 `datasets/<이름>` → `/data/danny/datasets/irc2026/<이름>`(rsync). HF 에도 `scripts/push_dataset_hf.py <이름>`(비공개).
- 실행 폴더: `/data/danny/irc2026_act` = 이 폴더의 `run_act_3090.sh`, `upload_ckpts_hf.py` + `.env.hf`(노트북 것을 scp, chmod 600).
- 결과: `/data/danny/outputs/irc2026/<NAME>/`, 로그 `<NAME>.log`, 업로드 로그 `<NAME>_upload.log`, pid `<NAME>.pid`.
- HF 모델 저장소(비공개): 브랜치 `step-010000` … = 그 step, `main` = 가장 최근(`danny1002/act_real_tplate_v1`과 같은 구조).
  받기: `hf download danny1002/act_real_tplate_v4 --revision step-050000 --local-dir outputs/hf_act_real_tplate_v4_step-050000`
- 원격 확인에서 `pgrep -f "name xxx"` 는 ssh 명령줄 자신과도 맞는다 → `pgrep -f "[l]erobot-train"`.

```bash
rsync -a scripts/remote_act/ danny@100.93.33.92:/data/danny/irc2026_act/
scp -p .env.hf danny@100.93.33.92:/data/danny/irc2026_act/.env.hf && ssh danny@100.93.33.92 chmod 600 /data/danny/irc2026_act/.env.hf
ssh danny@100.93.33.92 'cd /data/danny/irc2026_act && NAME=act_real_tplate_v4_100k DATASET=real_tplate_v4 \
  REPO=danny1002/act_real_tplate_v4 nohup setsid bash run_act_3090.sh > /dev/null 2>&1 &'
# 꺼졌으면 같은 명령에 RESUME=1
```

| 학습 | 컴퓨터 | 데이터 | 스텝 / 저장 | HF |
|---|---|---|---|---|
| act_real_tplate_v4_100k (11-12) | 3090 Ti, batch 8 | real_tplate_v4 (40개, 원본, YOLO 없음) | 100k / 10k | danny1002/act_real_tplate_v4 |
| act_real_tplate_v4_mark_100k (11-12) | OMEN 2호, batch 4 | real_tplate_v4_mark (40개, 레이저 끈 뒤 1 s 컷 + YOLO 끝점 표시) | 100k / 10k | danny1002/act_real_tplate_v4_mark |

OMEN 2호 실행(경로·batch 를 환경 변수로):
```bash
ssh ubuntu@100.77.131.80 'cd ~/irc2026_act && (NAME=act_real_tplate_v4_mark_100k DATASET=real_tplate_v4_mark \
  REPO=danny1002/act_real_tplate_v4_mark ENV=$HOME/irc2026_act/.venv OUTS=$HOME/irc2026_act/outputs \
  DATA=$HOME/irc2026_act/datasets BATCH=4 setsid nohup bash run_act_3090.sh > /dev/null 2>&1 < /dev/null &)'
```
