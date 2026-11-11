# 3090 Ti 원격 학습 (danny@100.93.33.92, tailscale)

노트북(RTX 5070 Laptop 8 GB)은 ACT 학습과 겹치면 메모리·발열 여유가 없어서 YOLO 는 3090 Ti 에서 돌린다.

- 기존 conda/venv 는 건드리지 않는다: `/data/danny/envs/lerobot060` 의 torch 2.11+cu130 만 쓰고,
  Ultralytics 8.4.190(+polars, matplotlib, scipy)은 `/data/danny/irc2026_c3yolo/yolo_runtime` 에 `--target` 으로 둔다.
  lerobot060 에는 pip 이 없어서 이 폴더는 노트북에서 `pip install --target … --no-deps --only-binary=:all:` 로 만들어 rsync 했다(같은 Python 3.12 / x86_64).
- 묶음 = 데이터셋 폴더 + `seamdet/train_tplate.py`(train.py 로 복사) + 시작 가중치 + 아래 run 스크립트.
  `nohup setsid bash run.sh > train.log 2>&1 &` 로 띄우고, 끝나면 `outputs/<name>/` 를 노트북 `outputs/seamdet/<name>/` 으로 rsync.
- 끝났는지 원격 확인할 때 `pgrep -f "name xxx"` 는 ssh 명령줄 자신과도 맞아서 영원히 '도는 중'이 된다 → `pgrep -f "[n]ame xxx"`.

| 스크립트 | 데이터 | 결과(노트북) |
|---|---|---|
| run_corner3_3090.sh | `seamdet/c3photo_data.py build` (사진 21장) | outputs/seamdet/corner3_photo_top |
| run_seam2_3090.sh   | `seamdet/combine_seam_data.py` 1차(corner3 점 순서 반대 — 실패) | outputs/seamdet/seam2_top |
| run_seam2b_3090.sh  | 같은 데이터, corner3 점 순서를 T판과 같게(k0 = 원본 오른쪽 끝) | outputs/seamdet/seam2b_top (기본) |
