"""WeldBot 관제 화면: 자율 실행을 지켜보고, 작업자가 실행·정지·초기 설정·토크 해제를 누르는 화면.

    .venv/bin/python scripts/monitor_gui.py            # http://127.0.0.1:8790
    bash scripts/run_monitor_gui.sh                    # 같은 것을 user unit weldbot-monitor-gui 로

녹화·실행 GUI(scripts/lerobot_gui.py, :8780)와 별개의 프로세스이고 그쪽 파일·포트를 쓰지 않는다.
이미 돌고 있는 것을 읽기만 한다:
  - 카메라: weldbot/camera_zmq.py 퍼블리셔(tcp 5558)를 구독해 WebSocket으로 전달
  - 손 감시: scripts/hand_guard.py 방송(tcp 5561)
  - 용접선 YOLO: scripts/seam_yolo_view.py(:8792)의 /api/status 를 조회(꺼져 있으면 선만 안 보인다)
  - 관절·명령: scripts/rollout_lerobot.py 가 step마다 쓰는 outputs/rollouts/<시각>/trace.jsonl
  - 실행 여부: 프로세스 목록(pgrep)
이 서버는 팔의 USB 포트를 열지 않는다. 그래서 실행 중이 아닐 때는 관절값이 없다(마지막 실행의 끝 자세).

조작 버튼(POST /api/control/<동작>)은 직접 프로세스를 띄우지 않고 녹화·실행 GUI(:8780) API로 넘긴다 —
팔을 쓰는 프로그램(녹화·실행·원위치·토크 해제)이 한 번에 하나만 돌게 하는 곳이 그쪽 하나이기 때문:
  run        = scripts/rollout_lerobot.py --auto-plate --seconds 60 (손 감시 인터록 항상 켬, 시작 자세에서 90° 넘게
               떨어져 있으면 움직이지 않음). 화면에서 정책을 고르면(body {"policy": <경로>}) --auto-plate 대신
               그 정책 + 그 정책이 학습한 데이터셋의 시작 자세·작업 문장(GET /api/policies)
  stop       = 실행 중이면 Ctrl+C(팔 멈춤 → 시작 자세로 복귀), 원위치 이동 중이면 그 자리에서 멈춤
  setup      = 카메라·손 감시·용접선 YOLO 켜고 scripts/arm_home.py --auto-plate(판 판정 → 시작 자세로 15°/s),
               정책을 골랐으면 그 정책의 시작 자세로
  torque-off = scripts/arm_torque.py --off(팔이 중력으로 내려옴 — 화면에서 확인을 받는다)
판 종류별 정책(GET/POST /api/control/weld)도 :8780 의 /api/weld/config(config/weld_policies.json)를 그대로 쓴다.
WELDBOT_MONITOR_CONTROL=0 이면 보기 전용(버튼 숨김, 조작 API 403).
"""
from __future__ import annotations

import asyncio
import contextlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
LASER_CLOSED = 17.0   # gripper command below this % presses the laser button (rollout_lerobot.install_weave)
BUCKET_S = 0.25       # chart resolution
STALL_S = 1.0         # no new trace line for this long while the process lives = the policy loop ended
GUARD_OFF_S = 1.0     # the guard sends a heartbeat every 0.1 s; silence this long = not running
SEAM_URL = "http://127.0.0.1:8792"   # seam YOLO viewer; this monitor loads no model itself
SEAM_OFF_S = 1.0      # no answer from the viewer for this long = not running
SEAM_STALE_S = 0.5    # a result older than this is not drawn (same budget as the camera picture)
ROLLOUTS = ROOT / "outputs/rollouts"
GUI_URL = os.environ.get("WELDBOT_GUI_URL", "http://127.0.0.1:8780").rstrip("/")
CONTROL = os.environ.get("WELDBOT_MONITOR_CONTROL", "1") != "0"
RUN_SECONDS = 60      # 실행 버튼 = rollout_lerobot.py --auto-plate --seconds 60
GUI_OFF_S = 2.0       # no answer from :8780 for this long = buttons off


class RunTracker:
    """Follows the newest outputs/rollouts/*/trace.jsonl and keeps what the page draws from it."""

    def __init__(self, folder=ROLLOUTS):
        self.folder = Path(folder)
        self.reset(None)

    def reset(self, run):
        self.run = run                 # folder of the run being followed
        self.offset, self.tail = 0, b""
        self.steps = 0
        self.last = None               # newest trace line
        self.prev_t = None
        self.buckets = []              # [t, max error in the bucket, laser on in the bucket]
        self.laser_s = 0.0
        self.laser_on = False
        self.events = []               # {"t", "kind", "text"}
        self.last_read = 0.0           # monotonic time new lines were last read
        self.mtime = 0.0

    def newest(self):
        runs = sorted(self.folder.glob("*/trace.jsonl"))
        return runs[-1].parent if runs else None

    def poll(self):
        run = self.newest()
        if run != self.run:
            self.reset(run)
        if run is None:
            return
        path = run / "trace.jsonl"
        try:
            with open(path, "rb") as file:
                file.seek(self.offset)
                data = file.read()
            self.mtime = path.stat().st_mtime
        except OSError:
            return
        if not data:
            return
        self.offset += len(data)
        *lines, self.tail = (self.tail + data).split(b"\n")
        for raw in lines:
            try:
                self.add(json.loads(raw))
            except (ValueError, KeyError, TypeError, IndexError):
                continue  # a torn or foreign line must not stop the monitor
        if lines:
            self.last_read = time.monotonic()

    def add(self, line):
        t, state, sent = float(line["t"]), line["state"], line["sent"]
        error = max(abs(sent[i] - state[i]) for i in range(6))  # arm joints; the gripper is the laser button
        laser = sent[6] < LASER_CLOSED
        if self.prev_t is not None and self.laser_on:
            self.laser_s += max(0.0, t - self.prev_t)
        if not self.events:
            self.events.append({"t": 0.0, "kind": "start", "text": "팔 제어 시작"})
        if laser != self.laser_on:
            self.events.append({"t": round(t, 1), "kind": "laser", "text": "레이저 ON" if laser else "레이저 OFF"})
        if self.buckets and t - self.buckets[-1][0] < BUCKET_S:
            bucket = self.buckets[-1]
            bucket[1], bucket[2] = max(bucket[1], round(error, 2)), bucket[2] or laser
        else:
            self.buckets.append([round(t, 2), round(error, 2), laser])
        self.steps += 1
        self.prev_t, self.laser_on, self.last = t, laser, line

    def mark(self, kind, text):
        """An event seen outside the trace (a hand), stamped with the run's latest time."""
        if self.last is not None:
            self.events.append({"t": round(float(self.last["t"]), 1), "kind": kind, "text": text})

    def summary(self):
        try:
            return json.loads((self.run / "summary.json").read_text())
        except (OSError, ValueError, TypeError):
            return None

    def view(self):
        if self.run is None or self.last is None:
            return {"id": self.run.name if self.run else None, "steps": 0}
        state, sent = self.last["state"], self.last["sent"]
        errors = [abs(sent[i] - state[i]) for i in range(6)]
        worst = max(range(6), key=errors.__getitem__)
        return {"id": self.run.name, "steps": self.steps, "t": round(float(self.last["t"]), 2),
                "state": state, "sent": sent, "error": {"deg": round(errors[worst], 2), "joint": worst},
                "laser_on": self.laser_on, "laser_s": round(self.laser_s, 1), "events": self.events[-6:]}

    def series(self):
        return {"t": [b[0] for b in self.buckets], "err": [b[1] for b in self.buckets],
                "laser": [int(b[2]) for b in self.buckets],
                "marks": [e["t"] for e in self.events if e["kind"] == "hand"]}


def started_at(pid):
    """Wall-clock start time of a process, from /proc (starttime is field 22 of stat, in clock ticks)."""
    ticks = int(Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[19])
    boot = next(int(line.split()[1]) for line in Path("/proc/stat").read_text().splitlines()
                if line.startswith("btime"))
    return boot + ticks / os.sysconf("SC_CLK_TCK")


def arm_processes():
    """Rollout/recording processes: {"rollout": {"pid", "seconds", "started"}, "record": {...}}."""
    out = subprocess.run(["pgrep", "-af", r"scripts/(record_lerobot|rollout_lerobot)\.py"],
                         capture_output=True, text=True).stdout.splitlines()
    found = {}
    for line in out:
        pid, _, command = line.partition(" ")
        kind = "rollout" if "rollout_lerobot" in command else "record"
        seconds = re.search(r"--seconds[ =]([0-9.]+)", command)
        try:
            started = started_at(pid)
        except (OSError, ValueError, IndexError):
            continue
        found.setdefault(kind, {"pid": int(pid), "seconds": float(seconds.group(1)) if seconds else None,
                                "started": started})
    return found


def phase_of(processes, tracker, now_mono):
    """idle | record | prepare | run | return, and whether the tracked run belongs to the live process."""
    rollout = processes.get("rollout")
    if rollout is None:
        return ("record" if "record" in processes else "idle"), False
    current = tracker.last is not None and tracker.mtime >= rollout["started"] - 1.0
    if not current:
        return "prepare", False
    return ("run" if now_mono - tracker.last_read < STALL_S else "return"), True


class Monitor:
    def __init__(self, folder=ROLLOUTS, processes=arm_processes):
        self.tracker = RunTracker(folder)
        self.processes_fn = processes
        self.processes = {}
        self.guard, self.guard_at = {}, 0.0       # last guard message, monotonic receive time
        self.hand_seen = False                    # edge detector for hand events during a run
        self.tripped_run = None                   # run id in which a hand was seen while running
        self.seam, self.seam_at = {}, 0.0         # last seam YOLO status, monotonic receive time
        self.guard_times = []                     # receive times of the last guard messages (rate)
        self.control, self.control_at = {}, 0.0   # last :8780 /api/state, monotonic receive time
        self.control_mtime = {}                   # job kind -> wall time it was last seen running

    def refresh(self):
        self.processes = self.processes_fn()
        self.tracker.poll()

    def guard_view(self, now):
        age = now - self.guard_at
        if not self.guard or age > GUARD_OFF_S:
            return {"on": False, "hand": None, "score": 0.0, "boxes": [], "error": None}
        scores = self.guard.get("score") or 0.0
        if isinstance(scores, list):
            scores = max(scores, default=0.0)
        times = [t for t in self.guard_times if now - t <= 2.0]
        rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 2 and times[-1] > times[0] else None
        return {"on": True, "hand": self.guard.get("hand"), "score": scores,
                "boxes": self.guard.get("boxes") or [], "error": self.guard.get("error"),
                "fps": rate and round(rate, 1), "age_ms": self.guard.get("frame_age_ms"),
                "detect_ms": self.guard.get("detect_ms")}

    def control_view(self, now):
        """Buttons: what :8780 is running (rollout / home / torque) and whether it answers."""
        c = self.control
        if not CONTROL:
            return {"enabled": False}
        if not c or now - self.control_at > GUI_OFF_S:
            return {"enabled": True, "gui": False, "busy": None, "log": [], "foreign": []}
        jobs = {k: (c.get(k) or {}) for k in ("rollout", "home", "torque", "record")}
        busy = next((k for k, j in jobs.items() if j.get("running")), None)
        last = busy or max(("rollout", "home", "torque"), key=lambda k: self.control_mtime.get(k, 0.0))
        rollout_log = jobs["rollout"].get("log") or []
        return {"enabled": True, "gui": True, "busy": busy, "last": last, "log": (jobs[last].get("log") or [])[-4:],
                "foreign": c.get("foreign") or [], "seconds": RUN_SECONDS,
                "armed": busy == "rollout" and any("손 감시 준비됨" in line for line in rollout_log)}

    def seam_view(self, now, wall=None):
        """Top-camera weld line from the YOLO viewer. pts are 0..1 in the unrotated picture, k=0 = start."""
        top = self.seam.get("top") or {}
        if not self.seam or now - self.seam_at > SEAM_OFF_S:
            return {"on": False, "model": False, "line": None}
        fresh = (time.time() if wall is None else wall) - (top.get("t") or 0.0) <= SEAM_STALE_S
        line = None
        if fresh and top.get("pts") and top.get("occlusion"):
            line = {"pts": top["pts"], "occ": top["occlusion"], "detected": bool(top.get("detected")),
                    "conf": top.get("conf") or 0.0, "infer_ms": top.get("infer_ms")}
        seen = [l for l in top.get("lines") or [] if l.get("detected")] if fresh else []
        best = max(seen, key=lambda l: l.get("conf") or 0.0, default=None)
        plate = best and {"name": best.get("name"), "conf": round(best.get("conf") or 0.0, 2)}
        return {"on": True, "model": bool(top.get("model")), "fresh": fresh, "line": line, "plate": plate}

    def snapshot(self):
        now = time.monotonic()
        guard = self.guard_view(now)
        phase, current = phase_of(self.processes, self.tracker, now)
        hand = guard["on"] and guard["hand"] is True
        if hand and not self.hand_seen and phase in ("run", "return") and current:
            self.tracker.mark("hand", "손 감지 → 정지, 원위치 복귀")
            self.tripped_run = self.tracker.run.name
        self.hand_seen = hand
        run = self.tracker.view()
        summary = self.tracker.summary() if phase in ("idle", "record") and run.get("steps") else None
        rollout = self.processes.get("rollout") or {}
        limit = rollout.get("seconds") if current or phase == "prepare" else (summary or {}).get("seconds")
        tripped = (summary or {}).get("hand_guard_tripped") or self.tripped_run == run.get("id")
        return {"phase": phase, "current": current, "limit_s": limit, "guard": guard, "run": run,
                "seam": self.seam_view(now), "control": self.control_view(now),
                "tripped": bool(tripped) and bool(run.get("steps")),
                "series_key": [run.get("id"), len(self.tracker.buckets), len(self.tracker.events)]}


PLATE_KEYWORD = {"tplate_seam": "tplate", "corner3_seam": "corner3"}   # which training datasets fit which plate


def policy_label(path, trained_on):
    """'real_corner3_v4_mark · 40k' from a policy folder and its training dataset."""
    step = re.search(r"(?:step-|checkpoints/)(\d{6})", path)
    k = f" · {int(step.group(1)) // 1000}k" if step else ""
    return f"{trained_on or Path(path).name}{k}"


def weld_choices(config, catalog):
    """Per plate: the current policy and the policies trained on that plate's datasets (current one always listed)."""
    options = {}
    for plate, entry in config["plates"].items():
        word = PLATE_KEYWORD.get(plate, "")
        fit = [p for p in catalog["policies"] if word and word in (p.get("trained_on") or "")] or catalog["policies"]
        if entry["policy"] not in {p["path"] for p in fit}:
            fit = [{"path": entry["policy"], "trained_on": None}] + fit
        options[plate] = [{"path": p["path"], "label": policy_label(p["path"], p.get("trained_on")),
                           "mark": (p.get("trained_on") or "").endswith("_mark")} for p in fit]
    plates = {k: {**e, "label": policy_label(e["policy"], e.get("dataset"))} for k, e in config["plates"].items()}
    return {"plates": plates, "labels": config.get("labels", {}), "options": options,
            "problems": config.get("problems", [])}


def create_app(monitor=None, camera_endpoint=None, guard_endpoint=None, seam_url=None):
    import zmq
    import zmq.asyncio
    from weldbot.camera_zmq import ENDPOINT as CAMERA, HWM, encode_browser_frame
    from weldbot.hand_interlock import ENDPOINT as GUARD

    monitor = monitor or Monitor()
    camera_endpoint, guard_endpoint = camera_endpoint or CAMERA, guard_endpoint or GUARD
    seam_url = (seam_url or os.environ.get("WELDBOT_SEAM_YOLO_URL", SEAM_URL)).rstrip("/") + "/api/status"
    frames = {}
    changed = asyncio.Condition()

    async def receive_frames(socket):
        sequence = 0
        while True:
            role, meta, jpeg = await socket.recv_multipart()
            sequence += 1
            frames[role.decode()] = sequence, json.loads(meta), jpeg
            async with changed:
                changed.notify_all()

    async def receive_guard(socket):
        while True:
            monitor.guard, monitor.guard_at = json.loads(await socket.recv()), time.monotonic()
            monitor.guard_times = (monitor.guard_times + [monitor.guard_at])[-64:]

    async def follow():
        while True:
            try:
                await asyncio.to_thread(monitor.refresh)
            except Exception:  # noqa: BLE001 - a bad file or pgrep hiccup must not end the monitor
                pass
            await asyncio.sleep(0.1)

    def read_seam():
        with urllib.request.urlopen(seam_url, timeout=0.5) as response:
            return json.load(response)

    async def follow_seam():
        while True:
            try:
                monitor.seam, monitor.seam_at = await asyncio.to_thread(read_seam), time.monotonic()
            except Exception:  # noqa: BLE001 - viewer off or restarting: seam_view turns it off after SEAM_OFF_S
                await asyncio.sleep(0.4)
            await asyncio.sleep(0.1)

    def gui(method, path, body=None, timeout=3.0):
        """Call the recording/rollout GUI (:8780). Returns (status, json)."""
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(GUI_URL + path, data=data, method=method,
                                         headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return response.status, json.load(response)
        except urllib.error.HTTPError as exc:
            try:
                return exc.code, json.load(exc)
            except ValueError:
                return exc.code, {"detail": str(exc)}

    async def follow_control():
        while CONTROL:
            try:
                status, body = await asyncio.to_thread(gui, "GET", "/api/state", None, 1.0)
                if status == 200:
                    for kind in ("rollout", "home", "torque"):  # which job ran last: its log is shown when idle
                        if (body.get(kind) or {}).get("running"):
                            monitor.control_mtime[kind] = time.time()
                    monitor.control, monitor.control_at = body, time.monotonic()
            except Exception:  # noqa: BLE001 - :8780 off or restarting: control_view turns the buttons off
                pass
            await asyncio.sleep(0.4)

    @contextlib.asynccontextmanager
    async def lifespan(_app):
        context = zmq.asyncio.Context()
        cameras, guard = context.socket(zmq.SUB), context.socket(zmq.SUB)
        for socket, endpoint in ((cameras, camera_endpoint), (guard, guard_endpoint)):
            socket.setsockopt(zmq.RCVHWM, HWM)
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt_string(zmq.SUBSCRIBE, "")
            socket.connect(endpoint)
        tasks = [asyncio.create_task(receive_frames(cameras)), asyncio.create_task(receive_guard(guard)),
                 asyncio.create_task(follow()), asyncio.create_task(follow_seam()),
                 asyncio.create_task(follow_control())]
        try:
            yield
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            cameras.close()
            guard.close()
            context.term()

    app = FastAPI(title="WeldBot 관제", lifespan=lifespan)
    app.mount("/monitor-assets", StaticFiles(directory=ROOT / "web/monitor_assets"), name="monitor-assets")

    @app.get("/")
    def page():
        return FileResponse(ROOT / "web/monitor.html", headers={"Cache-Control": "no-store"})

    @app.get("/api/state")
    def state():
        return {**monitor.snapshot(), "series": monitor.tracker.series()}

    def services_up():
        """Cameras, hand guard and the seam YOLO viewer for "초기 설정" (already running ones are left alone)."""
        for script, unit in (("run_camera_publisher.sh", "wang-cameras"), ("run_hand_guard.sh", "wang-hand-guard"),
                             ("run_seam_yolo.sh", "weldbot-seam-yolo")):
            if subprocess.run(["systemctl", "--user", "is-active", "--quiet", unit]).returncode != 0:
                subprocess.run(["bash", str(ROOT / "scripts" / script)], check=True, timeout=90,
                               capture_output=True)

    policy_cache = {"at": 0.0, "choices": None}

    def short_name(path):
        return path.removeprefix("outputs/").replace("/checkpoints/", " @ ").removesuffix("/pretrained_model")

    def policy_choices():
        """실행 정책: 자동(YOLO 판 판정) + config/weld_policies.json 의 판별 정책 + :8780 이 아는 나머지 정책.
        각 정책의 시작 자세 = 그 정책이 학습한 데이터셋(_cut 이면 원본). 시작 자세를 구할 수 없는 정책은 뺀다."""
        if policy_cache["choices"] is not None and time.monotonic() - policy_cache["at"] < 10.0:
            return policy_cache["choices"]
        s1, weld = gui("GET", "/api/weld/config")
        s2, cat = gui("GET", "/api/catalog", timeout=15.0)
        if s1 != 200 or s2 != 200:
            return None
        ds = {d["name"]: d for d in cat.get("datasets", []) if not d.get("error")}

        def start_of(name):
            for n in (name, (name or "").removesuffix("_cut")):
                if n in ds and ds[n].get("episodes", 0) > 0:
                    return n
            return None
        out = [{"id": "auto", "group": "auto", "label": "자동 — YOLO로 판 종류를 보고 선택"}]
        for plate, e in weld.get("plates", {}).items():
            plate_name = weld.get("labels", {}).get(plate, plate)
            out.append({"id": e["policy"], "group": "weld", "plate": plate_name,
                        "label": f"{plate_name} — {short_name(e['policy'])}", "dataset": e["dataset"], "task": e["task"]})
        listed = {c["id"] for c in out}
        for pol in cat.get("policies", []):
            start = start_of(pol.get("trained_on"))
            if pol["path"] in listed or start is None:
                continue
            task = (ds.get(pol.get("trained_on")) or ds[start]).get("task") or ds[start].get("task") or "용접선 레이저 추종"
            out.append({"id": pol["path"], "group": "other", "label": short_name(pol["path"]), "dataset": start,
                        "task": task})
        policy_cache.update(at=time.monotonic(), choices=out)
        return out

    @app.get("/api/policies")
    async def policies():
        choices = await asyncio.to_thread(policy_choices)
        if choices is None:
            return JSONResponse({"detail": "녹화·실행 GUI(:8780)에서 정책 목록을 못 받았습니다"}, 503)
        return {"choices": choices}

    async def chosen_policy(request):
        """요청 body {"policy": "auto" | 정책 경로} → None(자동) 또는 정책 항목. 모르는 정책이면 ValueError."""
        try:
            body = await request.json()
        except ValueError:
            body = {}
        want = (body or {}).get("policy") or "auto"
        if want == "auto":
            return None
        policy_cache["at"] = 0.0  # 누르는 순간의 목록으로 확인
        choices = await asyncio.to_thread(policy_choices) or []
        hit = next((c for c in choices if c["id"] == want), None)
        if hit is None:
            raise ValueError(f"정책을 찾지 못했습니다: {want}")
        return hit

    @app.get("/api/control/weld")
    async def weld_get():
        if not CONTROL:
            return JSONResponse({"detail": "보기 전용 화면입니다"}, 403)
        status, config = await asyncio.to_thread(gui, "GET", "/api/weld/config")
        if status != 200:
            return JSONResponse(config, status)
        status, catalog = await asyncio.to_thread(gui, "GET", "/api/catalog", None, 10.0)
        if status != 200:
            return JSONResponse(catalog, status)
        return weld_choices(config, catalog)

    @app.post("/api/control/weld")
    async def weld_set(choice: dict):
        if not CONTROL:
            return JSONResponse({"detail": "보기 전용 화면입니다"}, 403)
        if monitor.control_view(time.monotonic()).get("busy"):
            return JSONResponse({"detail": "실행·이동 중에는 정책을 바꿀 수 없습니다"}, 409)
        status, body = await asyncio.to_thread(gui, "POST", "/api/weld/config",
                                               {"plate": choice.get("plate"), "policy": choice.get("policy")})
        if status != 200:
            return JSONResponse(body, status)
        return await weld_get()

    @app.post("/api/control/{action}")
    async def control(action: str, request: Request):
        if not CONTROL:
            return JSONResponse({"detail": "보기 전용 화면입니다 (WELDBOT_MONITOR_CONTROL=0)"}, 403)
        now = time.monotonic()
        view = monitor.control_view(now)
        if not view.get("gui"):
            return JSONResponse({"detail": "녹화·실행 GUI(:8780)가 응답하지 않습니다 — bash scripts/run_lerobot_gui.sh"}, 503)
        try:
            pick = await chosen_policy(request) if action in ("run", "setup") else None
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, 400)
        if action == "run":
            guard = monitor.guard_view(now)
            if not guard["on"]:
                return JSONResponse({"detail": "손 감시(인터록)가 꺼져 있어 실행할 수 없습니다 — 초기 설정을 먼저 누르세요"}, 409)
            if guard["hand"] is not False:
                return JSONResponse({"detail": "작업 영역에 손이 보이거나 카메라를 못 봅니다 — 손을 빼고 다시 누르세요"}, 409)
            req = ({"auto_plate": True, "seconds": RUN_SECONDS} if pick is None else
                   {"policy": pick["id"], "dataset": pick["dataset"], "task": pick["task"], "seconds": RUN_SECONDS})
            status, body = await asyncio.to_thread(gui, "POST", "/api/rollout/start", req)
        elif action == "stop":
            busy = view.get("busy")
            if busy == "rollout":
                status, body = await asyncio.to_thread(gui, "POST", "/api/rollout/stop", {})
            elif busy == "home":
                status, body = await asyncio.to_thread(gui, "POST", "/api/arm/home/stop", {})
            else:
                return JSONResponse({"detail": "멈출 동작이 없습니다"}, 409)
        elif action == "setup":
            if view.get("busy"):
                return JSONResponse({"detail": "다른 동작이 진행 중입니다"}, 409)
            try:
                await asyncio.to_thread(services_up)
            except (subprocess.SubprocessError, OSError) as exc:
                return JSONResponse({"detail": f"카메라·손 감시·YOLO 시작 실패: {exc}"}, 500)
            status, body = await asyncio.to_thread(gui, "POST", "/api/arm/home",
                                                   {"auto_plate": True} if pick is None else {"dataset": pick["dataset"]})
        elif action == "torque-off":
            status, body = await asyncio.to_thread(gui, "POST", "/api/arm/torque-off", {})
        else:
            return JSONResponse({"detail": "run | stop | setup | torque-off"}, 404)
        return JSONResponse(body, status)

    async def hold(websocket, sender):
        try:
            while (await websocket.receive())["type"] != "websocket.disconnect":
                pass
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)

    async def forward_frames(websocket):
        sent = {}
        try:
            while True:
                async with changed:
                    await changed.wait_for(lambda: any(sent.get(role) != value[0] for role, value in frames.items()))
                for role in list(frames):
                    sequence, meta, jpeg = frames[role]  # read the slot only now: never send an old frame
                    if sent.get(role) != sequence:
                        sent[role] = sequence
                        await websocket.send_bytes(encode_browser_frame(meta, jpeg))
        except (WebSocketDisconnect, RuntimeError):
            pass

    async def forward_state(websocket):
        key = None
        try:
            while True:
                snapshot = monitor.snapshot()
                if snapshot["series_key"] != key:
                    key = snapshot["series_key"]
                    snapshot["series"] = monitor.tracker.series()
                await websocket.send_text(json.dumps(snapshot))
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, RuntimeError):
            pass

    @app.websocket("/ws/cam")
    async def cam(websocket: WebSocket):
        await websocket.accept()
        await hold(websocket, asyncio.create_task(forward_frames(websocket)))

    @app.websocket("/ws/state")
    async def live(websocket: WebSocket):
        await websocket.accept()
        await hold(websocket, asyncio.create_task(forward_state(websocket)))

    return app


if __name__ == "__main__":
    import uvicorn
    host = os.environ.get("WELDBOT_MONITOR_HOST", "127.0.0.1")
    port = int(os.environ.get("WELDBOT_MONITOR_PORT", "8790"))
    print(f"http://{host}:{port}", flush=True)
    uvicorn.run(create_app(), host=host, port=port, log_level="warning")
