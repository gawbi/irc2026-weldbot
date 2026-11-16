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

| act_tplate_v4_cut_b8_50k (11-12) | 3090 Ti, batch 8, seed 1000, workers 6 | real_tplate_v4_cut (40개, 1 s 컷, YOLO 없음) | 50k / 10k | danny1002/act_tplate_v4_cut_b8_50k |
| act_tplate_v4_mark_b8_50k (11-12) | 3090 Ti, batch 8, seed 1000, workers 6 (위와 동시) | real_tplate_v4_mark (같은 1 s 컷 + YOLO 끝점 표시) | 50k / 10k | danny1002/act_tplate_v4_mark_b8_50k |

YOLO 비교: 두 데이터는 같은 원본·같은 컷(40개, 44,869프레임)이라 차이는 상단 영상의 YOLO 표시뿐이다. corner3_v4_b16 은
22k 에서 멈춤(checkpoints/last=020000, RESUME=1 로 이어 감).

TensorBoard(노트북, lerobot 은 W&B 만 지원해서 로그 줄을 옮김): 환경은 `~/tbenv`(tensorboard 만 설치).
```bash
setsid nohup ~/tbenv/bin/python scripts/remote_act/log_to_tb.py --host danny@100.93.33.92 \
  --remote-dir /data/danny/outputs/irc2026 --runs act_tplate_v4_cut_b8_50k act_tplate_v4_mark_b8_50k \
  --logdir outputs/tb_act_yolo_compare > outputs/tb_act_yolo_compare/_sync.log 2>&1 < /dev/null &
setsid nohup ~/tbenv/bin/tensorboard --logdir outputs/tb_act_yolo_compare --port 6006 --host 127.0.0.1 \
  > outputs/tb_act_yolo_compare/_tb.log 2>&1 < /dev/null &      # http://127.0.0.1:6006
```

OMEN 2호 실행(경로·batch 를 환경 변수로):
```bash
ssh ubuntu@100.77.131.80 'cd ~/irc2026_act && (NAME=act_real_tplate_v4_mark_100k DATASET=real_tplate_v4_mark \
  REPO=danny1002/act_real_tplate_v4_mark ENV=$HOME/irc2026_act/.venv OUTS=$HOME/irc2026_act/outputs \
  DATA=$HOME/irc2026_act/datasets BATCH=4 setsid nohup bash run_act_3090.sh > /dev/null 2>&1 < /dev/null &)'
```

## RunPod → HF, 이어 학습 (11-12)

RunPod(A100 80 GB, Jupyter 접속 `.env.runpod`)에는 HF 토큰을 두지 않는다. 체크포인트는 노트북이 Jupyter `/files/`로 받아서
노트북에서 HF로 올린다.

- 학습: `run_act_runpod.sh`(팟 `/root/irc2026_act`), 설정은 3090과 같음(batch 8, 100k / 10k 저장). 데이터 변환·전송·학습 시작은 `auto_runpod_v4.sh`.
- 업로드: `pull_runpod_to_hf.py`가 노트북에서 계속 돌면서 새 10k 체크포인트를 받아(`outputs/runpod/<run>/checkpoints/<step>/`) 올린다.
  ```bash
  setsid nohup .venv/bin/python scripts/remote_act/pull_runpod_to_hf.py --run act_real_corner3_v4_mark_100k \
    --repo danny1002/act_real_corner3_v4_mark --steps 100000 >> logs/runpod/hf_pull_mark.log 2>&1 < /dev/null &
  ```
  주의: Jupyter는 `…/checkpoints`로 끝나는 contents 주소를 자기 노트북 체크포인트 API로 보내서 그 폴더 목록을 못 받는다 → step 폴더를 하나씩 확인한다.
- HF 저장소 구조: `checkpoints/<step>/{pretrained_model,training_state}`(lerobot 0.6 Hub 이어 학습 구조) + 루트 = 가장 최근 pretrained_model(추론용) + 브랜치 `step-0X0000`.
- 이어 학습(어느 컴퓨터든, 데이터셋은 그 컴퓨터에 rsync):
  ```bash
  lerobot-train --config_path=danny1002/act_real_corner3_v4_mark --resume=true \
    --dataset.root=<datasets>/real_corner3_v4_mark --output_dir=<outputs>/act_real_corner3_v4_mark_100k_resume --num_workers=8
  ```
  main 의 가장 큰 step 을 받아 그 step 부터 이어간다(옵티마이저·RNG 포함). 더 늘리려면 `--steps=150000` 처럼 덧붙인다.
  로컬 사본에서 이어 갈 때는 `--config_path=outputs/runpod/<run>/checkpoints/<step>/pretrained_model/train_config.json --resume=true` + 같은 덮어쓰기.

## 검증 분리 · 영상 변형 · 3090 은 학습만 (11-13)

배경과 결과는 `docs/ROBUSTNESS.md`. 여기서는 실행 방법만.

- **분할 파일** `splits/<원본>.json`(= 저장소의 `config/splits/`, `scripts/make_val_split.py` 가 만듦): 판 자리별 분할.
  `pos1` = 자리마다 1개 검증, `lpo` = 가운데 자리 하나를 통째로 뺌(+ 나머지 자리 1개씩).
- **`run_act_3090.sh` 추가 변수**: `VAL_SPLIT=splits/real_tplate_v4.json VAL_NAME=pos1|lpo`(학습에서 검증 에피소드를 뺌),
  `VAL_PARTS=val` 또는 `val_seen,val_unseen`, `VAL_WATCH=0`(그 컴퓨터에서 검증 안 돌림), `VAL_DEVICE=cpu|cuda`,
  `AUG=1`(영상 변형 `aug_light.json`), `UPLOAD=0`(HF 안 올림, 실험용), `SAVE=5000`(체크포인트 간격).
- **3090 Ti 는 학습만**(사용자 요청 11-13): `VAL_WATCH=0` 으로 띄우고, 검증은 노트북이 HF 에 올라온 체크포인트를 받아서 한다
  (`scripts/val_pull_hf.py`, user unit `weldbot-val-pull-<이름>`, 결과 `outputs/eval/<저장소>_val.jsonl`). 평가·시험을 3090 에서 돌리지 말 것.
- **OMEN 2호**: `val_watch.py` 가 학습과 같이 돌며 체크포인트마다 CPU 로 검증 → `<run>/val.jsonl`, 로그 `<NAME>_val.log`.
- **멈추기** `OUTS=<결과 폴더> bash stop_run.sh <NAME>` — 대기열·run 스크립트·학습·업로더·검증 감시를 이름으로 골라 끈다.
  ssh 한 줄에 `pkill -f run_act_3090.sh` 와 `bash run_act_3090.sh` 를 같이 쓰면 pkill 이 그 ssh 셸 자신을 죽인다(11-13 에 겪음).
- **대기열** `queue_omen_tplate_lpo.sh`: OMEN 에서 LPO 실험 두 개(표시 → 자름)를 차례로.

```bash
rsync -a --exclude __pycache__ scripts/remote_act/ danny@100.93.33.92:/data/danny/irc2026_act/      # splits/ 는 config/splits 를 복사해 둔 것
# 3090: T자 표시, 자리별 1개 검증 제외 + 영상 변형, 5천 스텝마다 저장·업로드, 검증은 노트북에서
ssh danny@100.93.33.92 'cd /data/danny/irc2026_act && (SAVE=5000 VAL_SPLIT=splits/real_tplate_v4.json VAL_NAME=pos1 VAL_WATCH=0 AUG=1 \
  NAME=act_real_tplate_v4_mark_valaug_100k DATASET=real_tplate_v4_mark REPO=danny1002/act_real_tplate_v4_mark_valaug \
  setsid nohup bash run_act_3090.sh > /dev/null 2>&1 < /dev/null &)'
systemd-run --user --collect --unit=weldbot-val-pull-mark --property=WorkingDirectory=$PWD $PWD/.venv/bin/python scripts/val_pull_hf.py \
  --repo danny1002/act_real_tplate_v4_mark_valaug --dataset real_tplate_v4_mark --split config/splits/real_tplate_v4.json --name pos1 --parts val --steps 100000
# OMEN 2호: LPO 실험(표시 → 자름), HF 업로드 없음
ssh ubuntu@100.77.131.80 'cd ~/irc2026_act && (SAVE=5000 setsid nohup bash queue_omen_tplate_lpo.sh > /dev/null 2>&1 < /dev/null &)'
```

| 학습 | 컴퓨터 | 데이터 | 스텝 / 저장 | HF |
|---|---|---|---|---|
| act_real_tplate_v4_mark_valaug_100k (11-13) | 3090 Ti, batch 8 | real_tplate_v4_mark 중 32개(pos1 검증 8개 제외) + 영상 변형 | 100k / 5k | danny1002/act_real_tplate_v4_mark_valaug |
| act_real_tplate_v4_mark_lpo_100k (11-13) | OMEN 2호, batch 4 | real_tplate_v4_mark 중 28개(LPO: 자리 (401,287) 5개 + 자리별 1개 제외) + 영상 변형 | 100k / 5k | 없음(실험) |
| act_real_tplate_v4_cut_lpo_100k (11-13, 위 다음) | OMEN 2호, batch 4 | real_tplate_v4_cut, 같은 LPO 분할 + 영상 변형 | 100k / 5k | 없음(실험) |
