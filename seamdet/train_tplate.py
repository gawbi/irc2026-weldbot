"""T판 용접선 YOLO-pose 학습(이 노트북, 8 GB). 데이터는 seamdet/tplate_data.py.

  PYTHONPATH=outputs/yolo_runtime .venv/bin/python -m seamdet.train_tplate --view top --name tplate_top
  # 꺼졌으면 이어서: ... --resume outputs/seamdet/tplate_top/weights/last.pt

좌우 뒤집기는 켠다: data.yaml 의 flip_idx 가 k ↔ N-1-k 로 바꿔서 k=0 은 늘 '영상 오른쪽 끝(시작)'이 된다.
"""
import argparse
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--view", choices=("top", "wrist"), default="top")
    ap.add_argument("--data", default="datasets/tplate_yolo")
    ap.add_argument("--model", default="outputs/seamdet/pretrained/yolo11n-pose.pt")
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--name", default=None)
    ap.add_argument("--project", default="outputs/seamdet")
    ap.add_argument("--kobj", type=float, default=1.0, help="키포인트 보임(가림) 손실 가중치. 1.0이면 가림 경계가 1~3점 번짐 → 4.0")
    ap.add_argument("--lr0", type=float, default=0.01)
    ap.add_argument("--patience", type=int, default=12, help="조기 종료(0 = 끔). 검증 mAP 가 0.995 로 붙어 있어서 "
                    "이어 학습에서는 2 에포크째를 best 로 잡고 14 에포크에 멈춘 적이 있다 → 이어 학습은 0, 평가는 last.pt")
    ap.add_argument("--resume", default=None, help="last.pt 경로 — 끊긴 학습 이어 가기")
    a = ap.parse_args()
    if a.resume:
        YOLO(a.resume).train(resume=True)
        return
    YOLO(a.model).train(
        data=os.path.abspath(os.path.join(a.data, a.view, "data.yaml")), epochs=a.epochs, imgsz=a.imgsz,
        batch=a.batch, device=0, workers=a.workers, project=os.path.abspath(a.project),
        name=a.name or f"tplate_{a.view}", exist_ok=True, patience=a.patience, save_period=5,
        fliplr=0.5, flipud=0.0, degrees=5.0, translate=0.15, scale=0.4, mosaic=0.5, close_mosaic=8, mixup=0.0,
        hsv_h=0.01, hsv_s=0.4, hsv_v=0.4, cos_lr=True, plots=True, kobj=a.kobj, lr0=a.lr0)


if __name__ == "__main__":
    main()
