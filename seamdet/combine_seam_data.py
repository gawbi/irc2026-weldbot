"""T판 직선 + corner3 V 를 한 YOLO-pose(클래스 2개)로 합친 데이터. 모델이 판 종류를 직접 구분한다.

  .venv/bin/python -m seamdet.combine_seam_data --out datasets/seam2_yolo/top

  클래스 0 tplate_seam  ← datasets/tplate_yolo_clip/top (선 끝을 판 가장자리에서 자른 라벨, k0 = 오른쪽 시작점)
  클래스 1 corner3_seam ← datasets/c3photo_yolo/top     (안쪽 V, k0 = 왼쪽 끝, k5 = 모서리)
  - 두 판 모두 키포인트 22 = 위치 11 + 보임 11 이라 한 모델에 같이 들어감(flip_idx k ↔ 10-k 도 같음).
  - corner3 쪽 neg_* (T판 장면을 빈 라벨로 넣은 것)는 뺀다: 통합 모델에선 T판이 정답이라 '없음'으로 가르치면 안 됨.
  - corner3 는 장 수가 적어(학습 792) --repeat 배 복제해 비율을 맞춘다(YOLO 증강이 매번 달라 같은 사진이 아님).
  - 점 순서를 두 판 같게: corner3 원래 라벨은 k0 = 왼쪽 끝이라 뒤집어서 k0 = 오른쪽 끝(T판과 같음).
    YOLO-pose 의 점 위치 출력은 클래스가 달라도 같은 머리를 쓰므로, 방향이 반대면 corner3 점이 좌우가 섞여
    가운데로 쪼그라든다(11-11 첫 통합 학습: corner3 끝점 오차 중앙값 96 px, 모서리만 맞음).
"""
import argparse
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
NAMES = {0: "tplate_seam", 1: "corner3_seam"}


def reverse_kpts(line, n=11):
    """'cls cx cy w h' + 키포인트 2n×3 → 앞 n 개, 뒤 n 개 각각 순서를 뒤집음(k ↔ n-1-k)."""
    v = line.split()
    head, k = v[:5], [v[5 + 3 * i:8 + 3 * i] for i in range(2 * n)]
    k = k[:n][::-1] + k[n:][::-1]
    return " ".join(head + [x for t in k for x in t])


def copy_split(src, dst, split, cls, repeat=1, skip_prefix=("neg_",), reverse=False):
    n = 0
    for img in sorted((src / "images" / split).glob("*.jpg")):
        if img.name.startswith(skip_prefix):
            continue
        lines = (src / "labels" / split / (img.stem + ".txt")).read_text().split("\n")
        lab = [f"{cls} " + l.split(" ", 1)[1] for l in lines if l.strip()]
        lab = "\n".join(reverse_kpts(l) if reverse else l for l in lab) + "\n"
        for r in range(repeat):
            stem = f"{NAMES[cls]}_{img.stem}" + (f"_r{r}" if repeat > 1 else "")
            shutil.copyfile(img, dst / "images" / split / f"{stem}.jpg")
            (dst / "labels" / split / f"{stem}.txt").write_text(lab)
            n += 1
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tplate", default="datasets/tplate_yolo_clip/top")
    ap.add_argument("--corner3", default="datasets/c3photo_yolo/top")
    ap.add_argument("--out", default="datasets/seam2_yolo/top")
    ap.add_argument("--repeat", type=int, default=4, help="corner3 학습 복제 배수")
    a = ap.parse_args()
    out = ROOT / a.out
    for s in ("train", "val"):
        for d in ("images", "labels"):
            (out / d / s).mkdir(parents=True, exist_ok=True)
    counts = {}
    for s in ("train", "val"):
        counts[s] = {"tplate_seam": copy_split(ROOT / a.tplate, out, s, 0),
                     "corner3_seam": copy_split(ROOT / a.corner3, out, s, 1, a.repeat if s == "train" else 1,
                                                reverse=True)}
    flip = list(range(11))[::-1] + list(range(11, 22))[::-1]
    (out / "data.yaml").write_text(
        f"path: {out}\ntrain: images/train\nval: images/val\nkpt_shape: [22, 3]\nflip_idx: {flip}\n"
        "names:\n  0: tplate_seam\n  1: corner3_seam\n")
    (out / "meta.json").write_text(json.dumps({"sources": {"tplate_seam": a.tplate, "corner3_seam": a.corner3},
                                               "corner3_repeat": a.repeat, "corner3_reversed": True, "counts": counts}, indent=1))
    print(json.dumps(counts, ensure_ascii=False))


if __name__ == "__main__":
    main()
