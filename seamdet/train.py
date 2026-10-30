"""YOLO-seg 학습(Thor). 용접선은 가는 띠라서 마스크 해상도를 올린다(mask_ratio 2 = 1/2 해상도, 기본 4).

  ~/seamdet-venv/bin/python -m seamdet.train --data datasets/seamdet/v1/data.yaml --model yolo11s-seg.pt --epochs 80 --name v1_s
  ~/seamdet-venv/bin/python -m seamdet.train --data datasets/seamdet/v12.yaml --model outputs/seamdet/v1_s/weights/last.pt --time 5 --name v12_s
"""
import argparse
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--model", default="yolo11s-seg.pt")
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--mask-ratio", type=int, default=2)
    ap.add_argument("--project", default="outputs/seamdet")
    ap.add_argument("--name", default="run")
    ap.add_argument("--fraction", type=float, default=1.0, help="학습 데이터 일부만(빠른 점검)")
    ap.add_argument("--time", type=float, default=None, help="학습 시간 예산(시간) — 주면 에포크 수 대신 이 시간에 맞춰 끝냄(야간 자동)")
    a = ap.parse_args()
    YOLO(a.model).train(
        data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=0, workers=a.workers,
        # 절대 경로: 상대 경로면 Ultralytics 전역 설정 runs_dir(Thor 는 다른 프로젝트 PAI-Vision/runs) 아래로 들어감
        project=os.path.abspath(a.project), name=a.name, exist_ok=True, fraction=a.fraction,
        mask_ratio=a.mask_ratio, overlap_mask=False,
        # 색·밝기는 합성 단계에서 이미 크게 흔들었고, 여기서는 기하·색 증강을 더한다(뒤집기는 좌우만: 위아래는 중력 방향 단서를 깸)
        hsv_h=0.02, hsv_s=0.6, hsv_v=0.5, degrees=10, translate=0.1, scale=0.5, fliplr=0.5, flipud=0.0,
        mosaic=1.0, close_mosaic=10, cos_lr=True, patience=30, plots=True, time=a.time)


if __name__ == "__main__":
    main()
