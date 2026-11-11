"""T판 용접선 YOLO 보기 전용: 직선 + 가림 정도(파랑 → 빨강). 로봇·녹화 GUI 와 별개 프로세스.

  # 녹화된 에피소드에 덧그린 영상(검증용)
  PYTHONPATH=outputs/yolo_runtime .venv/bin/python scripts/seam_yolo_view.py render \
      --dataset datasets/real_tplate_v1 --episode 27 --role top --out outputs/seam_yolo/ep27_top.mp4

  # 실시간: 카메라 ZMQ 퍼블리셔(scripts/camera_zmq.py pub)를 구독만 함 → http://127.0.0.1:8792
  PYTHONPATH=outputs/yolo_runtime .venv/bin/python scripts/seam_yolo_view.py serve

USB 장치를 열지 않고 서보에 아무것도 보내지 않는다. 손목 모델이 없으면 손목 칸은 원본만 보인다.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldbot.seam_yolo import DEFAULT_WEIGHTS, LaserProgress, LineState, SeamLineYolo, draw, prefer_engine, trackers  # noqa: E402
from pydantic import BaseModel  # noqa: E402


# FastAPI 본문 모델은 모듈 최상위에: `from __future__ import annotations` 때문에 함수 안 클래스는 해석이 안 돼
# 쿼리 인자로 잘못 잡힌다(손목 라벨 저장이 이 문제로 422 였음).
class Shot(BaseModel):
    tag: str = "corner3"


class Label(BaseModel):
    id: str
    points: list[list[float]] | None = None


class PhotoLabel(BaseModel):
    """사진 라벨 탭: corner3 안쪽 V(바닥–벽 만나는 선) 꼭짓점 3개(0..1, 원본 영상 기준) 또는 null(선 없음)."""
    tag: str
    stamp: str
    role: str = "top"
    points: list[list[float]] | None = None


def render(a):
    import av
    from seamdet.tplate_data import episodes, iter_frames
    m = SeamLineYolo(a.weights or DEFAULT_WEIGHTS[a.role], imgsz=a.imgsz, alpha=a.alpha, latch=a.latch)
    row = episodes(a.dataset).loc[a.episode]
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    stats = {"frames": 0, "detected": 0, "ms": []}
    with av.open(str(out), "w") as c:
        s = None
        for i, rgb in iter_frames(a.dataset, row, a.role):
            if a.role == "wrist" and rgb.shape[1] > 960:
                rgb = cv2.resize(rgb, (960, 540), interpolation=cv2.INTER_AREA)
            st = m.update(rgb, now=i / 30)
            img = draw(rgb, st, a.role)
            cv2.putText(img, f"ep{a.episode} f{i}", (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 0), 1, cv2.LINE_AA)
            if s is None:
                s = c.add_stream("libx264", rate=30)
                s.width, s.height, s.pix_fmt = img.shape[1], img.shape[0], "yuv420p"
                s.options = {"crf": "23", "preset": "veryfast"}
            for p in s.encode(av.VideoFrame.from_ndarray(img, format="rgb24")):
                c.mux(p)
            stats["frames"] += 1
            stats["detected"] += st.detected
            stats["ms"].append(st.infer_ms)
        for p in s.encode():
            c.mux(p)
    ms = np.asarray(stats["ms"][5:] or [0])
    print(json.dumps({"out": str(out), "frames": stats["frames"], "detected": stats["detected"],
                      "infer_ms_median": round(float(np.median(ms)), 1)}, ensure_ascii=False))


class Worker(threading.Thread):
    """카메라 하나: 최신 프레임 → YOLO(모델 여러 개면 전부) → 덧그린 JPEG 한 장(최신만).
    상단은 T판 직선 + corner3 V 를 같이 돌려서 놓인 판에 맞는 쪽이 그려진다."""

    def __init__(self, role, config, weights, imgsz, max_fps, latch=True, color="laser"):
        super().__init__(daemon=True, name=f"seam-yolo-{role}")
        # color: "laser" = 레이저 점이 지나간 시간으로 파랑→빨강(용접 진행), "occlusion" = 가려진 정도
        self.color = color
        from weldbot.camera_zmq import ZmqCapture
        self.role, self.max_fps = role, max_fps
        self.cap = ZmqCapture(role, config)
        paths = [weights] if isinstance(weights, (str, Path)) else list(weights or [])
        # .pt 옆에 더 새 TensorRT 엔진이 있으면 엔진(predict 8.1 → 3.8 ms, docs/YOLO_TENSORRT.md). WELDBOT_SEAM_ENGINE=0 이면 .pt
        paths = [prefer_engine(wp) if wp else wp for wp in paths]
        print(f"[{role}] 용접선 YOLO: {', '.join(str(wp) for wp in paths if wp)}", flush=True)
        # groups: 가중치마다 [따라갈 객체…]. 통합 모델(클래스 2개)은 한 번 추론해 클래스별 객체가 나눠 씀
        # conf 0.5: 진짜 판은 0.9 이상. 판을 바꾸거나 손이 지나갈 때 잠깐 생기는 약한 오검출(~0.3)은 그리지 않음
        self.groups = [trackers(wp, imgsz=imgsz, latch=latch, conf=0.5) for wp in paths if wp and Path(wp).exists()]
        self.models = [(t.name or Path(str(wp)).stem, t) for g in self.groups for t in g]
        self.laser = {id(t): LaserProgress() for _, t in self.models}
        self.model = self.models[0][1] if self.models else None   # 예전 코드·화면 호환(첫 모델)
        self.jpeg, self.info, self.seq = None, {"role": role, "model": bool(self.models)}, 0
        self.lock = threading.Lock()
        self.want_reset = False

    def reset(self):
        self.want_reset = True   # 추론 스레드가 다음 프레임 전에 지운다(상태를 한 스레드만 만지게)

    def run(self):
        last_id = None
        while True:
            t0 = time.monotonic()
            try:
                pkt = self.cap.latest()
            except Exception as exc:  # 카메라 없음
                with self.lock:
                    self.info = {"role": self.role, "model": bool(self.models), "error": str(exc)}
                time.sleep(0.3)
                continue
            if pkt.frame_id == last_id:
                time.sleep(0.01)
                continue
            last_id = pkt.frame_id
            rgb = np.asarray(pkt.rgb)
            if rgb.shape[1] > 960:
                rgb = cv2.resize(rgb, (960, int(rgb.shape[0] * 960 / rgb.shape[1])), interpolation=cv2.INTER_AREA)
            if self.models:
                if self.want_reset:
                    self.want_reset = False
                    for _, m in self.models:
                        m.reset()
                        self.laser[id(m)].reset()
                h, w = rgb.shape[:2]
                img, lines = rgb, []
                results = {}
                for g in self.groups:
                    res = g[0].infer(rgb)
                    for t in g:
                        results[id(t)] = res
                for row, (name, m) in enumerate(self.models):
                    st = m.update(rgb, result=results[id(m)])
                    if self.color == "laser":   # 선 위치는 YOLO, 색은 레이저 노출
                        lp_pts, lvl, spot = self.laser[id(m)].update(rgb, st.pts, time.monotonic())
                        st = LineState(pts=lp_pts, occ=lvl, conf=st.conf, detected=st.detected, infer_ms=st.infer_ms)
                    img = draw(img, st, f"{self.role}:{name.replace('_seam', '')}", row=row,
                               word="welded" if self.color == "laser" else "occluded")
                    # pts: 원본(회전 안 한) 영상 기준 0..1. 8780 화면이 직접 덧그린다.
                    lines.append({"name": name, "shape": m.shape, "detected": st.detected, "conf": round(st.conf, 3),
                                  "occlusion": None if st.occ is None else [round(float(o), 3) for o in st.occ],
                                  "pts": None if st.pts is None else [[round(float(x) / w, 5), round(float(y) / h, 5)]
                                                                       for x, y in st.pts],
                                  "infer_ms": round(st.infer_ms, 1)})
                main = next((l for l in lines if l["pts"]), lines[0])   # 예전 형식 필드 = 선이 있는 첫 모델
                info = {"role": self.role, "model": True, "detected": main["detected"], "conf": main["conf"],
                        "occlusion": main["occlusion"], "pts": main["pts"], "name": main["name"],
                        "latch": self.models[0][1].latch, "infer_ms": round(sum({id(r): r["ms"] for r in results.values()}.values()), 1),
                        "lines": lines, "color_mode": self.color, "t": time.time()}
            else:
                img = rgb
                info = {"role": self.role, "model": False}
            ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
            with self.lock:
                self.jpeg, self.info, self.seq = buf.tobytes(), info, self.seq + 1
            time.sleep(max(0.0, 1 / self.max_fps - (time.monotonic() - t0)))


POOL = ROOT / "datasets/tplate_yolo/wrist_pool"
CLICKS = ROOT / "datasets/tplate_yolo/wrist_clicks.json"
CORNER3_TOP = ROOT / "outputs/seamdet/corner3_photo_top/weights/last.pt"   # 3090 Ti 학습(사진 21장, 11-11)
# T판 직선 + corner3 V 통합(클래스 2개, 두 판 모두 k0 = 원본 오른쪽 끝). 3090 Ti, 11-11 21:40. seamdet/eval_seam2.py
SEAM2_TOP = ROOT / "outputs/seamdet/seam2b_top/weights/last.pt"
PHOTOS = ROOT / "datasets/yolo_photos"   # 사진 찍기 버튼: datasets/yolo_photos/<이름>/<시각>_<top|wrist>.jpg + index.jsonl


def pool(a):
    """손목 라벨용 프레임 모음: 에피소드마다 every 프레임 간격, 960x540 JPEG. 에피소드를 번갈아 섞은 순서를 저장."""
    from seamdet.tplate_data import episodes, iter_frames
    POOL.mkdir(parents=True, exist_ok=True)
    per_ep = []
    for ds in a.datasets:
        name = Path(ds).name
        for ep, row in episodes(ds).iterrows():
            ids = []
            for i, rgb in iter_frames(ds, row, "wrist"):
                if i % a.every != a.every // 2:
                    continue
                fid = f"{name}_ep{ep:03d}_{i:05d}"
                small = cv2.resize(rgb, (960, 540), interpolation=cv2.INTER_AREA)
                cv2.imwrite(str(POOL / f"{fid}.jpg"), cv2.cvtColor(small, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92])
                ids.append(fid)
            rng = np.random.default_rng(ep)
            rng.shuffle(ids)
            per_ep.append(ids)
            print(fid, len(ids), flush=True)
    order = [ids[k] for k in range(max(map(len, per_ep))) for ids in per_ep if k < len(ids)]
    (POOL / "order.json").write_text(json.dumps(order))
    print(f"{len(order)} frames → {POOL}")


def serve(a):
    import uvicorn
    from fastapi import FastAPI, HTTPException
    from fastapi.responses import FileResponse, JSONResponse, StreamingResponse

    config = json.loads((ROOT / "config/camera_sources.json").read_text())
    workers = {}
    for role in a.roles:
        w = Worker(role, config, a.weights_top if role == "top" else a.weights_wrist, a.imgsz, a.max_fps, latch=a.latch,
                   color=a.color)
        w.start()
        workers[role] = w
    app = FastAPI()
    # :8780 녹화·실행 GUI 가 사진 찍기(JSON POST)·가림 초기화를 부른다 → 다른 포트라 CORS(사전 요청 OPTIONS 포함) 허용
    from fastapi.middleware.cors import CORSMiddleware
    app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["GET", "POST"], allow_headers=["Content-Type"])

    @app.get("/")
    def page():
        return FileResponse(ROOT / "web/seam_yolo.html")

    @app.get("/api/status")
    def status():
        out = {}
        for r, w in workers.items():
            with w.lock:
                out[r] = dict(w.info)
        # 녹화·실행 GUI(:8780) 화면이 이 결과를 받아 실시간 카메라 위에 선을 그린다(다른 포트라 CORS 허용, 읽기 전용).
        return JSONResponse(out, headers={"Cache-Control": "no-store", "Access-Control-Allow-Origin": "*"})

    @app.post("/api/reset")
    def reset():
        # 가림 래치 초기화(빨강으로 굳은 선을 다시 파랑부터). :8780 화면 버튼이 부른다.
        for w in workers.values():
            w.reset()
        return JSONResponse({"ok": True}, headers={"Access-Control-Allow-Origin": "*"})

    # ---- 사진 찍기: 상단·손목 원본 JPEG(퍼블리셔가 보낸 그대로, 덧그림 없음)를 함께 저장 → YOLO 라벨용 ----
    import re as _re
    tag_ok = _re.compile(r"^[A-Za-z0-9_-]{1,40}$")
    shot_lock = threading.Lock()

    def shot_index(tag):
        f = PHOTOS / tag / "index.jsonl"
        try:
            return [json.loads(l) for l in f.read_text().splitlines() if l.strip()]
        except OSError:
            return []

    @app.post("/api/capture")
    def capture(shot: Shot):
        if not tag_ok.match(shot.tag):
            raise HTTPException(400, "이름은 영문·숫자·_·- 만")
        got, errors = {}, {}
        for r, w in workers.items():
            try:
                got[r] = w.cap.latest()      # 0.5 s 넘은 프레임은 거부
            except Exception as exc:
                errors[r] = str(exc)
        if not got:
            raise HTTPException(503, "저장할 새 프레임 없음: " + "; ".join(f"{k} {v}" for k, v in errors.items()))
        folder = PHOTOS / shot.tag
        folder.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}"
        files = {}
        for r, pkt in got.items():
            name = f"{stamp}_{r}.jpg"
            (folder / name).write_bytes(pkt.jpeg)
            files[r] = {"file": name, "frame_id": pkt.frame_id, "size": [int(pkt.rgb.shape[1]), int(pkt.rgb.shape[0])],
                        "age_ms": round((time.monotonic_ns() - pkt.published_ns) / 1e6, 1)}
        rec = {"stamp": stamp, "time": time.time(), "tag": shot.tag, "files": files, "missing": errors}
        with shot_lock:
            with open(folder / "index.jsonl", "a") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            n = len(shot_index(shot.tag))
        return {"ok": True, "count": n, **rec}

    @app.get("/api/capture/{tag}")
    def capture_list(tag: str):
        if not tag_ok.match(tag):
            raise HTTPException(400)
        rows = shot_index(tag)
        return {"tag": tag, "count": len(rows), "last": rows[-5:][::-1]}

    @app.get("/photos/{tag}/{name}")
    def photo(tag: str, name: str):
        f = PHOTOS / tag / Path(name).name
        if not tag_ok.match(tag) or f.suffix != ".jpg" or not f.exists():
            raise HTTPException(404)
        return FileResponse(f, headers={"Cache-Control": "no-store"})

    # ---- 사진 라벨: datasets/yolo_photos/<이름>/labels_<role>.json {stamp: [[u,v]×3] | null} ----
    def photo_labels(tag, role):
        try:
            return json.loads((PHOTOS / tag / f"labels_{role}.json").read_text())
        except (OSError, ValueError):
            return {}

    @app.get("/api/photolabel/{tag}/{role}")
    def photolabel_list(tag: str, role: str):
        if not tag_ok.match(tag) or role not in ("top", "wrist"):
            raise HTTPException(400)
        labels = photo_labels(tag, role)
        drafts = photo_labels(tag, role + "_auto")   # seamdet/c3photo_data.py draft 가 만든 자동 초안
        items = [{"stamp": r["stamp"], "file": r["files"][role]["file"], "label": labels.get(r["stamp"], "none"),
                  "draft": drafts.get(r["stamp"])}
                 for r in shot_index(tag) if role in r["files"]]
        for it in items:   # "none" = 아직 안 함, None = '선 없음'으로 저장함
            it["done"] = it["label"] != "none"
            if not it["done"]:
                it["label"] = None
        return {"tag": tag, "role": role, "items": items, "labeled": sum(i["done"] for i in items)}

    @app.post("/api/photolabel")
    def photolabel_save(lab: PhotoLabel):
        if not tag_ok.match(lab.tag) or lab.role not in ("top", "wrist"):
            raise HTTPException(400)
        if lab.stamp not in {r["stamp"] for r in shot_index(lab.tag)}:
            raise HTTPException(404, "사진 없음")
        if lab.points is not None and (len(lab.points) != 3 or any(len(p) != 2 for p in lab.points)):
            raise HTTPException(400, "점 3개")
        with shot_lock:
            d = photo_labels(lab.tag, lab.role)
            d[lab.stamp] = lab.points
            f = PHOTOS / lab.tag / f"labels_{lab.role}.json"
            tmp = f.with_suffix(".tmp")
            tmp.write_text(json.dumps(d, indent=0))
            tmp.replace(f)
        return {"ok": True, "labeled": len(d)}

    @app.get("/stream/{role}.mjpg")
    async def stream(role: str):
        if role not in workers:
            raise HTTPException(404)
        w = workers[role]

        async def gen():
            seen = -1
            while True:
                with w.lock:
                    jpeg, seq = w.jpeg, w.seq
                if jpeg is not None and seq != seen:
                    seen = seq
                    yield b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                await asyncio.sleep(0.02)

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=f")

    from fastapi.responses import Response

    skipped = set()
    lab_lock = threading.Lock()

    def clicks():
        try:
            return json.loads(CLICKS.read_text())
        except (OSError, ValueError):
            return {}

    @app.get("/api/label/next")
    def label_next():
        try:
            order = json.loads((POOL / "order.json").read_text())
        except (OSError, ValueError):
            return {"done": True, "labeled": 0, "with_line": 0}
        done = clicks()
        n_line = sum(v is not None for v in done.values())
        for fid in order:
            if fid not in done and fid not in skipped:
                skipped.add(fid)  # 같은 세션에서 '건너뛰기' 후 다시 안 나오게
                return {"done": False, "id": fid, "labeled": len(done), "with_line": n_line}
        return {"done": True, "labeled": len(done), "with_line": n_line}

    @app.get("/api/label/frame/{fid}.jpg")
    def label_frame(fid: str):
        f = POOL / f"{Path(fid).name}.jpg"
        if not f.exists():
            raise HTTPException(404)
        return Response(f.read_bytes(), media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.post("/api/label")
    def label_save(lab: Label):
        if not (POOL / f"{Path(lab.id).name}.jpg").exists():
            raise HTTPException(404)
        if lab.points is not None and (len(lab.points) != 2 or any(len(p) != 2 for p in lab.points)):
            raise HTTPException(400, "두 점")
        with lab_lock:
            d = clicks()
            d[lab.id] = lab.points
            tmp = CLICKS.with_suffix(".tmp")
            tmp.write_text(json.dumps(d, indent=0))
            tmp.replace(CLICKS)
        return {"ok": True, "labeled": len(d)}

    print(f"http://{a.host}:{a.port}", flush=True)
    uvicorn.run(app, host=a.host, port=a.port, log_level="warning")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("render")
    r.add_argument("--dataset", default="datasets/real_tplate_v1")
    r.add_argument("--episode", type=int, required=True)
    r.add_argument("--role", choices=("top", "wrist"), default="top")
    r.add_argument("--weights", default=None)
    r.add_argument("--imgsz", type=int, default=640)
    r.add_argument("--alpha", type=float, default=0.25, help="가림 EMA(작을수록 천천히 변함)")
    r.add_argument("--out", required=True)
    r.add_argument("--latch", action=argparse.BooleanOptionalAction, default=True,
                   help="한 번 가려진(빨강) 점은 계속 빨강 유지(--no-latch: 다시 보이면 파랑으로)")
    s = sub.add_parser("serve")
    s.add_argument("--roles", nargs="+", default=["top", "wrist"])
    s.add_argument("--weights-top", nargs="+", default=[str(SEAM2_TOP)] if SEAM2_TOP.exists()
                   else [str(DEFAULT_WEIGHTS["top"]), str(CORNER3_TOP)],
                   help="상단 모델(여러 개면 모두 돌려 겹쳐 그림). 기본: T판+corner3 통합 1개(없으면 단일 모델 2개)")
    s.add_argument("--weights-wrist", default=str(DEFAULT_WEIGHTS["wrist"]))
    s.add_argument("--imgsz", type=int, default=640)
    s.add_argument("--color", choices=("laser", "occlusion"), default="laser",
                   help="선 색 기준: laser = 레이저가 지나간 곳이 빨강(용접 진행), occlusion = 가려진 곳이 빨강")
    s.add_argument("--max-fps", type=float, default=15)
    s.add_argument("--latch", action=argparse.BooleanOptionalAction, default=True,
                   help="한 번 가려진(빨강) 점은 계속 빨강 유지(--no-latch: 다시 보이면 파랑으로)")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=int(os.environ.get("WELDBOT_SEAM_YOLO_PORT", "8792")))
    p = sub.add_parser("pool")
    p.add_argument("--datasets", nargs="+", default=["datasets/real_tplate_v1"])
    p.add_argument("--every", type=int, default=60)
    a = ap.parse_args()
    {"render": render, "serve": serve, "pool": pool}[a.cmd](a)


if __name__ == "__main__":
    main()
