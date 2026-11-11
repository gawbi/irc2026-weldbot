"""용접선 YOLO 포즈 모델 .pt → ONNX → TensorRT FP16 엔진, 그리고 같은 검증 이미지로 .pt 와 엔진 결과·속도 비교.

  PYTHONPATH=outputs/trt_runtime:outputs/yolo_runtime .venv/bin/python scripts/export_seam_trt.py \
      --weights outputs/seamdet/seam2b_top/weights/last.pt --data datasets/seam2_yolo/top

엔진은 .pt 옆에 같은 이름(.engine, .onnx)으로 생긴다. 엔진은 만든 GPU·TensorRT 버전에서만 돈다(다른 PC 면 다시 만들 것).
비교: 클래스마다 가장 높은 검출 하나끼리 키포인트 위치 차(px), 보임 확률 차, 신뢰도 차, 검출 유무 불일치, 추론 시간(predict 전체).
"""
import argparse
import json
from pathlib import Path
import re
import sys
import time
import warnings

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldbot.seam_yolo import kpt_count, load_yolo  # noqa: E402

VIS_TH = 0.6  # 가림 판정 경계: SeamLineYolo 의 vis_hi 0.85 / vis_lo 0.35 사이 가운데(가림 정도 0.6)


def patch_fp16_converter():
    """TensorRT 11 은 FP16 빌더 플래그가 없어(강한 타입만) ultralytics 가 ONNX 를 nvidia-modelopt 로 FP16 변환한다.
    modelopt 는 torch·CUDA 툴킷까지 새로 끌고 와서, 대신 onnxconverter-common 으로 바꾼다.
    헤드의 디코딩(DFL softmax, 앵커·stride 좌표 계산, concat)은 FP32 로 남긴다: 640 px 근처 좌표는 FP16 에서 0.5 px 단위."""
    import onnx
    from onnxconverter_common import float16
    from ultralytics.utils.export import engine as eng

    def convert(onnx_file, quantize, dataset, shape, dynamic, prefix):
        if quantize != 16:
            raise RuntimeError("INT8 은 지원 안 함(FP16 만)")
        m = onnx.load(onnx_file)
        idx = [re.match(r"/model\.(\d+)/", n.name) for n in m.graph.node]
        head = max(int(x.group(1)) for x in idx if x)  # 마지막 블록 = Pose 헤드
        keep = [n.name for n in m.graph.node if n.name.startswith(f"/model.{head}/") and "/cv" not in n.name]
        out = str(Path(onnx_file).with_suffix(".fp16.onnx"))
        # 남는 Cast 쌍 정리 단계가 node_block_list + keep_io_types 에서 ValueError 를 낸다(라이브러리 버그).
        # 정리만 하는 단계라 끈다 — 남은 Cast 는 TensorRT 가 합친다.
        float16.remove_unnecessary_cast_node = lambda graph: None
        warnings.filterwarnings("ignore", module="onnxconverter_common")
        onnx.save(float16.convert_float_to_float16(m, keep_io_types=True, node_block_list=keep), out)
        print(f"FP16 변환(헤드 model.{head} 디코딩 {len(keep)} 노드 FP32 유지) → {out}", flush=True)
        return out

    eng.modelopt_quantize_onnx = convert


def best_per_class(r, n):
    out = {}
    if r.keypoints is None or len(r.boxes) == 0:
        return out
    conf = r.boxes.conf.cpu().numpy()
    cls = r.boxes.cls.cpu().numpy().astype(int)
    kp = r.keypoints.data.cpu().numpy()
    for c in np.unique(cls):
        i = int(np.where(cls == c, conf, -1).argmax())
        out[int(c)] = {"conf": float(conf[i]), "pos": kp[i, :n, :2], "vis": kp[i, n:, 2]}
    return out


def timed(model, img, imgsz, multi):
    t0 = time.perf_counter()
    r = model.predict(img, imgsz=imgsz, conf=0.25, device=0, verbose=False,
                      max_det=8 if multi else 1, agnostic_nms=multi)[0]
    return r, (time.perf_counter() - t0) * 1e3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", default="outputs/seamdet/seam2b_top/weights/last.pt")
    ap.add_argument("--data", default="datasets/seam2_yolo/top", help="images/val 이 있는 폴더")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--workspace", type=float, default=2.0, help="TensorRT 빌드 작업 메모리 GiB")
    ap.add_argument("--limit", type=int, default=0, help="비교 이미지 수(0 = 전부)")
    ap.add_argument("--skip-export", action="store_true", help="이미 만든 .engine 으로 비교만")
    a = ap.parse_args()
    pt = Path(a.weights)
    engine = pt.with_suffix(".engine")

    if not a.skip_export:
        t0 = time.time()
        model = load_yolo(pt)  # ultralytics 경로를 sys.path 에 넣은 뒤 패치
        patch_fp16_converter()
        out = model.export(format="engine", half=True, imgsz=a.imgsz, device=0, simplify=True,
                                   workspace=a.workspace, dynamic=False, batch=1, verbose=False)
        print(f"엔진 생성 {out} ({time.time() - t0:.0f} s, {Path(out).stat().st_size / 1e6:.1f} MB)", flush=True)
        engine = Path(out)

    m_pt, m_trt = load_yolo(pt), load_yolo(engine)
    n = kpt_count(m_pt)
    if kpt_count(m_trt, 0) != n or dict(m_trt.names) != dict(m_pt.names):
        raise SystemExit(f"엔진 메타데이터 불일치: kpt {kpt_count(m_trt, 0)} vs {n}, names {m_trt.names} vs {m_pt.names}")
    multi = len(m_pt.names) > 1
    files = sorted((ROOT / a.data / "images/val").glob("*.jpg"))
    if a.limit:
        files = files[:: max(1, len(files) // a.limit)][: a.limit]
    print(f"비교 이미지 {len(files)} 장, 클래스 {dict(m_pt.names)}, 키포인트 {n}", flush=True)

    warm = cv2.imread(str(files[0]))
    for _ in range(10):
        timed(m_pt, warm, a.imgsz, multi), timed(m_trt, warm, a.imgsz, multi)

    ms = {"pt": [], "trt": []}
    dpos, dvis, dconf, flips = [], [], [], 0
    gt_err = {"pt": [], "trt": []}          # 정답 클래스 검출의 키포인트 평균 오차(px)
    gt_vis = {"pt": 0, "trt": 0}            # 가림 판정(보임 확률 > VIS_TH) 이 라벨과 맞은 점 수
    occ_flip = occ_total = 0                # PT 와 엔진의 가림 판정이 다른 점 수
    for f in files:
        img = cv2.imread(str(f))
        rp, tp = timed(m_pt, img, a.imgsz, multi)
        rt, tt = timed(m_trt, img, a.imgsz, multi)
        ms["pt"].append(tp)
        ms["trt"].append(tt)
        bp, bt = best_per_class(rp, n), best_per_class(rt, n)
        for c in set(bp) | set(bt):
            if c not in bp or c not in bt:
                flips += 1
                continue
            dpos.append(np.linalg.norm(bp[c]["pos"] - bt[c]["pos"], axis=1).max())
            dvis.append(np.abs(bp[c]["vis"] - bt[c]["vis"]).max())
            dconf.append(abs(bp[c]["conf"] - bt[c]["conf"]))
            occ_flip += int(((bp[c]["vis"] > VIS_TH) != (bt[c]["vis"] > VIS_TH)).sum())
            occ_total += n
        lab_file = f.parent.parent.parent / "labels/val" / (f.stem + ".txt")
        lab = lab_file.read_text().split() if lab_file.exists() else []
        if lab:  # 형식: cls cx cy w h + 2N×(x, y, v) 정규화 — 앞 N 개 = 위치, 뒤 N 개의 v = 보임
            h, w = img.shape[:2]
            k = np.asarray(lab[5:], float).reshape(-1, 3) * [w, h, 1]
            gt, gvis = k[:n, :2], k[n:, 2] > 0
            for key, b in (("pt", bp), ("trt", bt)):
                if int(lab[0]) in b:
                    d = b[int(lab[0])]
                    gt_err[key].append(np.linalg.norm(d["pos"] - gt, axis=1).mean())
                    gt_vis[key] += int(((d["vis"] > VIS_TH) == gvis).sum())

    dpos, dvis, dconf = map(np.asarray, (dpos, dvis, dconf))
    q = lambda x: {"median": round(float(np.median(x)), 3), "p95": round(float(np.percentile(x, 95)), 3),
                   "max": round(float(np.max(x)), 3)} if len(x) else None
    rep = {"weights": str(pt), "engine": str(engine), "images": len(files), "pairs": int(len(dpos)),
           "detect_mismatch": flips,
           "kpt_px_maxdiff": q(dpos), "vis_maxdiff": q(dvis), "conf_diff": q(dconf),
           "occ_flip": f"{occ_flip}/{occ_total}",
           "ms_pt": q(np.asarray(ms["pt"])), "ms_trt": q(np.asarray(ms["trt"]))}
    for key in ("pt", "trt"):
        rep[f"gt_kpt_px_{key}"] = q(np.asarray(gt_err[key]))
        rep[f"gt_vis_acc_{key}"] = round(gt_vis[key] / max(1, len(gt_err[key]) * n) * 100, 2)
    print(json.dumps(rep, ensure_ascii=False, indent=1))
    engine.with_suffix(".compare.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
