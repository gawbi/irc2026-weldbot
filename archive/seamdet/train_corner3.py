"""3면 코너 ㄱ자 학습: 상단 = yolo11s-pose(꼭짓점 3개), 손목 = yolo11s-seg(선 1·2).

  python -m seamdet.train_corner3 --view top --data datasets/corner3 --epochs 40 --name corner3_top
  python -m seamdet.train_corner3 --view wrist --data datasets/corner3 --epochs 40 --name corner3_wrist

선 번호는 형상의 방향으로만 구분되므로 좌우·상하 뒤집기를 끈다(뒤집으면 1·2가 바뀐 거울상이 된다).
"""
import argparse
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--view", choices=("top", "wrist"), required=True)
    ap.add_argument("--data", default="datasets/corner3")
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--name", required=True)
    ap.add_argument("--project", default="outputs/seamdet")
    a = ap.parse_args()
    model = "yolo11s-pose.pt" if a.view == "top" else "yolo11s-seg.pt"
    extra = {"mask_ratio": 2} if a.view == "wrist" else {}
    YOLO(model).train(
        data=os.path.join(a.data, a.view, "data.yaml"), epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=0,
        workers=a.workers, project=os.path.abspath(a.project), name=a.name, exist_ok=True, patience=15,
        fliplr=0.0, flipud=0.0, degrees=8.0, mosaic=0.3, close_mosaic=10, mixup=0.0, hsv_h=0.01, hsv_s=0.4, hsv_v=0.4,
        **extra)


if __name__ == "__main__":
    main()
