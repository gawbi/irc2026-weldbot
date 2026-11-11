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
from weldbot.seam_yolo import DEFAULT_WEIGHTS, SeamLineYolo, draw  # noqa: E402


def render(a):
    import av
    from seamdet.tplate_data import episodes, iter_frames
    m = SeamLineYolo(a.weights or DEFAULT_WEIGHTS[a.role], imgsz=a.imgsz, alpha=a.alpha)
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
    """카메라 하나: 최신 프레임 → YOLO → 덧그린 JPEG 한 장(최신만)."""

    def __init__(self, role, config, weights, imgsz, max_fps):
        super().__init__(daemon=True, name=f"seam-yolo-{role}")
        from weldbot.camera_zmq import ZmqCapture
        self.role, self.max_fps = role, max_fps
        self.cap = ZmqCapture(role, config)
        self.model = SeamLineYolo(weights, imgsz=imgsz) if weights and Path(weights).exists() else None
        self.jpeg, self.info, self.seq = None, {"role": role, "model": bool(self.model)}, 0
        self.lock = threading.Lock()

    def run(self):
        last_id = None
        while True:
            t0 = time.monotonic()
            try:
                pkt = self.cap.latest()
            except Exception as exc:  # 카메라 없음
                with self.lock:
                    self.info = {"role": self.role, "model": bool(self.model), "error": str(exc)}
                time.sleep(0.3)
                continue
            if pkt.frame_id == last_id:
                time.sleep(0.01)
                continue
            last_id = pkt.frame_id
            rgb = np.asarray(pkt.rgb)
            if rgb.shape[1] > 960:
                rgb = cv2.resize(rgb, (960, int(rgb.shape[0] * 960 / rgb.shape[1])), interpolation=cv2.INTER_AREA)
            if self.model:
                st = self.model.update(rgb)
                img = draw(rgb, st, self.role)
                occ = None if st.occ is None else [round(float(o), 3) for o in st.occ]
                info = {"role": self.role, "model": True, "detected": st.detected, "conf": round(st.conf, 3),
                        "occlusion": occ, "infer_ms": round(st.infer_ms, 1)}
            else:
                img = rgb
                info = {"role": self.role, "model": False}
            ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
            with self.lock:
                self.jpeg, self.info, self.seq = buf.tobytes(), info, self.seq + 1
            time.sleep(max(0.0, 1 / self.max_fps - (time.monotonic() - t0)))


POOL = ROOT / "datasets/tplate_yolo/wrist_pool"
CLICKS = ROOT / "datasets/tplate_yolo/wrist_clicks.json"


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
        w = Worker(role, config, a.weights_top if role == "top" else a.weights_wrist, a.imgsz, a.max_fps)
        w.start()
        workers[role] = w
    app = FastAPI()

    @app.get("/")
    def page():
        return FileResponse(ROOT / "web/seam_yolo.html")

    @app.get("/api/status")
    def status():
        out = {}
        for r, w in workers.items():
            with w.lock:
                out[r] = dict(w.info)
        return JSONResponse(out, headers={"Cache-Control": "no-store"})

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

    from pydantic import BaseModel
    from fastapi.responses import Response

    class Label(BaseModel):
        id: str
        points: list[list[float]] | None = None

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
    s = sub.add_parser("serve")
    s.add_argument("--roles", nargs="+", default=["top", "wrist"])
    s.add_argument("--weights-top", default=str(DEFAULT_WEIGHTS["top"]))
    s.add_argument("--weights-wrist", default=str(DEFAULT_WEIGHTS["wrist"]))
    s.add_argument("--imgsz", type=int, default=640)
    s.add_argument("--max-fps", type=float, default=15)
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=int(os.environ.get("WELDBOT_SEAM_YOLO_PORT", "8792")))
    p = sub.add_parser("pool")
    p.add_argument("--datasets", nargs="+", default=["datasets/real_tplate_v1"])
    p.add_argument("--every", type=int, default=60)
    a = ap.parse_args()
    {"render": render, "serve": serve, "pool": pool}[a.cmd](a)


if __name__ == "__main__":
    main()
