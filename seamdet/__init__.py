"""용접선(접촉선) 2D 검출 — 합성 데이터(MuJoCo 절차 생성) + YOLO-seg (10-27~).

scene_gen.py  : 무작위 장면(모양·바닥·조명·카메라·가림) + 보이는 용접선 자동 라벨
gen_dataset.py: 병렬 생성 → YOLO-seg 데이터셋(train/val/test/test_holdout)
train.py      : Ultralytics YOLO-seg 학습
infer.py      : 마스크 → 중심선 폴리라인, 정답 대비 평가
"""
