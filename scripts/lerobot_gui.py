"""Web GUI for LeRobot episode recording and policy rollout on the real SO-102 arms.

    .venv/bin/python scripts/lerobot_gui.py            # http://127.0.0.1:8780
    bash scripts/run_lerobot_gui.sh                    # also starts the cameras, keeps running

Recording runs scripts/record_lerobot.py with --control-dir: the buttons write a command file that
sets the same flags as lerobot's keys (→ save / ← re-record / Esc stop). In GUI mode the global
keyboard listener is off: keys typed in other windows ended a session on 11-11.
"Run robot" starts scripts/rollout_lerobot.py; Stop sends SIGINT (= Ctrl+C: the arm holds, then
walks back to where the run started). Only one of the two can run at a time (both open the arms).
"""
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
PY = ROOT / ".venv/bin/python"
STATE = ROOT / "outputs/gui"
RECORD_DIR = STATE / "record"
NAME = re.compile(r"^[A-Za-z0-9_\-]{1,64}$")
app = FastAPI(title="WeldBot LeRobot GUI")
jobs: dict[str, subprocess.Popen] = {}


# ---------- process bookkeeping ----------
def pid_file(kind):
    return STATE / f"{kind}.pid"


def alive(kind):
    job = jobs.get(kind)
    if job is not None:
        return job.poll() is None
    try:  # survives a GUI restart: the job may still be running from before
        pid = int(pid_file(kind).read_text())
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
    except (OSError, ValueError):
        return False
    return any(name in cmdline for name in (b"record_lerobot", b"rollout_lerobot", b"trim_episodes", b"make_reference",
                                            b"arm_home", b"arm_torque"))


def pid_of(kind):
    job = jobs.get(kind)
    if job is not None:
        return job.pid
    try:
        return int(pid_file(kind).read_text())
    except (OSError, ValueError):
        return None


def foreign_arm_users():
    """Recording/rollout started outside this GUI (a terminal). Teleop is stopped by the scripts."""
    out = subprocess.run(["pgrep", "-af", r"scripts/(record_lerobot|rollout_lerobot)\.py"],
                         capture_output=True, text=True).stdout.splitlines()
    mine = {pid_of(k) for k in ("record", "rollout") if alive(k)}
    return [line for line in out if int(line.split()[0]) not in mine]


def launch(kind, args):
    if alive("record") or alive("rollout") or alive("home") or alive("torque"):
        raise HTTPException(409, "녹화·로봇 실행·원위치 이동·토크 해제 중 하나가 이미 진행 중입니다")
    if others := foreign_arm_users():
        raise HTTPException(409, "다른 프로그램이 팔을 쓰고 있습니다: " + "; ".join(o[:120] for o in others))
    STATE.mkdir(parents=True, exist_ok=True)
    log = open(STATE / f"{kind}.log", "w", encoding="utf-8")
    log.write(f"$ {' '.join(map(str, args))}\n")
    log.flush()
    env = {**os.environ, "PYTHONUNBUFFERED": "1"}
    job = subprocess.Popen([str(PY), *map(str, args)], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                           stdin=subprocess.DEVNULL, env=env, start_new_session=True)
    jobs[kind] = job
    pid_file(kind).write_text(str(job.pid))
    return job.pid


def log_tail(kind, lines=14):
    try:
        text = (STATE / f"{kind}.log").read_text(encoding="utf-8", errors="replace")
    except OSError:
        return []
    out = []
    for raw in text.replace("\r", "\n").splitlines():
        line = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", raw).strip()
        if not line or line.startswith(("Svt[", "Fetching")):
            continue
        if out and re.sub(r"[0-9.]+초$", "", line) == re.sub(r"[0-9.]+초$", "", out[-1]):
            out[-1] = line  # countdown lines overwrite each other
        else:
            out.append(line)
    return out[-lines:]


# ---------- datasets and policies ----------
def datasets():
    import pandas as pd
    result = []
    for info_path in sorted((ROOT / "datasets").glob("*/meta/info.json")):
        root = info_path.parent.parent
        if root.name.startswith("."):
            continue
        try:
            info = json.loads(info_path.read_text())
            lengths, task = [], ""
            ep_files = sorted((root / "meta/episodes").glob("*/*.parquet"))
            if ep_files:
                eps = pd.concat([pd.read_parquet(f, columns=["episode_index", "length"]) for f in ep_files])
                lengths = [round(n / info["fps"], 1) for n in eps.sort_values("episode_index")["length"]]
            tasks = root / "meta/tasks.parquet"
            if tasks.exists():
                task = str(pd.read_parquet(tasks).index[0])
            seam_file = root / "meta/seam_features.json"
            seam = json.loads(seam_file.read_text()) if seam_file.exists() else {"marker": False, "state": False}
            result.append({"name": root.name, "episodes": info["total_episodes"], "frames": info["total_frames"], "seam": seam,
                           "fps": info["fps"], "lengths": lengths, "task": task,
                           "modified": info_path.stat().st_mtime})
        except Exception as exc:  # a dataset being written right now
            result.append({"name": root.name, "error": str(exc)[:120]})
    return sorted(result, key=lambda d: -d.get("modified", 0))


def policies():
    found = []
    for config in (ROOT / "outputs").glob("**/config.json"):
        folder = config.parent
        if (folder / "model.safetensors").exists() and ".cache" not in folder.parts:
            trained_on = None
            try:  # the dataset this policy was trained on: its start pose is the right one to walk to
                ds = json.loads((folder / "train_config.json").read_text())["dataset"]
                trained_on = Path(ds.get("root") or ds["repo_id"]).name
            except (OSError, ValueError, KeyError, TypeError):
                pass
            found.append({"path": str(folder.relative_to(ROOT)), "trained_on": trained_on,
                          "modified": (folder / "model.safetensors").stat().st_mtime})
    return sorted(found, key=lambda p: -p["modified"])


def latest_trace():
    runs = sorted((ROOT / "outputs/rollouts").glob("*/trace.jsonl"))
    if not runs:
        return None
    folder = runs[-1].parent
    summary = folder / "summary.json"
    return {"folder": str(folder.relative_to(ROOT)),
            "summary": json.loads(summary.read_text()) if summary.exists() else None}


# ---------- API ----------
class RecordStart(BaseModel):
    dataset: str
    task: str = Field(min_length=1, max_length=200)
    episodes: int = Field(ge=1, le=500)
    seconds: float = Field(ge=5, le=600)
    reset: float = Field(ge=1, le=600)
    far_align: bool = False
    hand_guard: bool = True
    seam_marker: bool = False
    seam_state: bool = False


class RecordCommand(BaseModel):
    command: str


class RolloutStart(BaseModel):
    policy: str = ""
    dataset: str = ""
    task: str = Field(default="", max_length=200)
    auto_plate: bool = False   # "용접 시작": YOLO 판 판정 → config/weld_policies.json 정책
    seconds: float = Field(ge=5, le=300)
    weave_deg: float = Field(default=0.0, ge=0, le=5)
    weave_hz: float = Field(default=1.0, gt=0, le=4)
    weave_joint: str = "wrist_flex"
    far_align: bool = False
    approach: bool = False
    light_match: bool = False  # 카메라 밝기를 학습 때와 맞춤(weldbot/light_match.py). 11-13 사용자 결정: 기본은 끔(:8790 실행도 끔)


class DeleteEpisode(BaseModel):
    dataset: str
    episode: int = Field(ge=0)


@app.get("/")
def page():
    return FileResponse(ROOT / "web/lerobot_gui.html")


@app.get("/api/state")
def state():
    record = None
    try:
        record = json.loads((RECORD_DIR / "status.json").read_text())
    except (OSError, ValueError):
        pass
    return {"now": time.time(),
            "record": {"running": alive("record"), "status": record, "log": log_tail("record")},
            "rollout": {"running": alive("rollout"), "log": log_tail("rollout"), "trace": latest_trace()},
            "trim": {"running": alive("trim"), "log": log_tail("trim", 6)},
            "guard": guard_state(),
            "home": {"running": alive("home"), "log": log_tail("home", 3)},
            "torque": {"running": alive("torque"), "log": log_tail("torque", 3)},
            "foreign": foreign_arm_users()}


_guard = None


def guard_state():
    """Hand-guard service and what it currently reports (no servo access)."""
    global _guard
    active = subprocess.run(["systemctl", "--user", "is-active", "--quiet", "wang-hand-guard"]).returncode == 0
    if not active:
        return {"active": False, "problem": None}
    if _guard is None:
        from weldbot.hand_interlock import HandInterlock
        _guard = HandInterlock()
    return {"active": True, "problem": _guard.problem()}


@app.post("/api/guard/{action}")
def guard_action(action: str):
    if action == "start":
        subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
        subprocess.run(["bash", str(ROOT / "scripts/run_hand_guard.sh")], check=True)
    elif action == "stop":
        if alive("rollout"):
            raise HTTPException(409, "로봇 실행 중에는 손 감시를 끌 수 없습니다")
        subprocess.run(["systemctl", "--user", "stop", "wang-hand-guard"])
    else:
        raise HTTPException(404, "start | stop")
    return {"ok": True}


# ---------- training monitor (read-only: parses lerobot-train logs, never starts or stops training) ----------
TRAIN_LOGS = ROOT / "outputs"
TQDM = re.compile(r"(\d+)/(\d+) \[([\d:]+)<([\d:?]+),\s*([\d.]+)?\s*(?:step/s|s/step|it/s)?")
LOSS = re.compile(r"\bstep:\S+ .*?\bloss:([\d.]+)")
_train_cache: dict[str, dict] = {}


def _parse_train_log(path):
    """Incremental: only the bytes added since the last poll are read (logs are 1-2 MB of tqdm)."""
    c = _train_cache.setdefault(str(path), {"offset": 0, "rest": "", "step": 0, "total": None, "elapsed": None,
                                            "eta": None, "rate": None, "loss": [], "ended": False, "error": None,
                                            "output_dir": None})
    size = path.stat().st_size
    if size < c["offset"]:  # truncated / rewritten: start over
        _train_cache.pop(str(path))
        return _parse_train_log(path)
    with open(path, "rb") as f:
        f.seek(c["offset"])
        new = f.read(size - c["offset"])
    c["offset"] = size
    text = c["rest"] + new.decode("utf-8", "replace")
    cut = max(text.rfind("\r"), text.rfind("\n"))
    text, c["rest"] = text[:cut + 1], text[cut + 1:]
    if c["output_dir"] is None and (m := re.search(r"'output_dir': '([^']+)'", text)):
        c["output_dir"] = m.group(1)
    for seg in re.split(r"[\r\n]", text):
        if (m := LOSS.search(seg)):
            c["loss"].append((c["step"], float(m.group(1))))
        elif (m := TQDM.search(seg)) and "Training" in seg:
            c["step"], c["total"] = int(m.group(1)), int(m.group(2))
            c["elapsed"], c["eta"], c["rate"] = m.group(3), m.group(4), m.group(5) and float(m.group(5))
            c["error"] = None  # progress after an error line (e.g. a resume appended to the log)
        elif "End of training" in seg:
            c["ended"] = True
        elif re.search(r"Traceback|CUDA out of memory|Error:", seg):
            c["error"] = seg.strip()[:200]
    return c


def gpu_now():
    try:
        rows = (ROOT / "logs/thermal" / f"{time.strftime('%Y%m%d')}.csv").read_text().strip().splitlines()
        head, last = rows[0].split(","), rows[-1].split(",")
        row = dict(zip(head, last))
        return {k: row.get(k) for k in ("time", "gpu_c", "gpu_w", "gpu_util", "gpu_mem_mb", "cpu_c", "fan1_rpm", "fan_mode")}
    except (OSError, IndexError):
        return None


@app.get("/api/train")
def train_status(limit: int = 4):
    logs = sorted((p for p in TRAIN_LOGS.glob("*_20*.log") if p.is_file()), key=lambda p: p.stat().st_mtime,
                  reverse=True)
    out = []
    for p in logs[:12]:
        c = _parse_train_log(p)
        if not c["total"]:
            continue  # not a lerobot-train log
        age = time.time() - p.stat().st_mtime
        state = ("done" if c["ended"] else "error" if c["error"] else "running" if age < 120 else "stopped")
        run_dir = ROOT / (c["output_dir"] or f"outputs/{p.stem}")
        ckpts = sorted((d.name for d in (run_dir / "checkpoints").glob("[0-9]*") if d.is_dir()), key=int) \
            if (run_dir / "checkpoints").is_dir() else []
        loss = c["loss"]
        if len(loss) > 200:
            loss = loss[::-(-len(loss) // 200)] + [loss[-1]]
        out.append({"name": p.stem, "log": str(p.relative_to(ROOT)), "state": state, "step": c["step"],
                    "total": c["total"], "elapsed": c["elapsed"], "eta": c["eta"], "rate": c["rate"],
                    "loss": loss, "last_loss": c["loss"][-1][1] if c["loss"] else None, "error": c["error"],
                    "age_s": round(age), "checkpoints": ckpts[-3:], "run_dir": str(run_dir.relative_to(ROOT) if run_dir.is_relative_to(ROOT) else run_dir)})
        if len(out) >= limit:
            break
    return {"runs": out, "gpu": gpu_now()}


@app.get("/api/catalog")
def catalog():
    return {"datasets": datasets(), "policies": policies()}


@app.post("/api/record/start")
def record_start(req: RecordStart):
    if not NAME.match(req.dataset):
        raise HTTPException(400, "데이터셋 이름은 영문·숫자·_·- 만 사용")
    RECORD_DIR.mkdir(parents=True, exist_ok=True)
    (RECORD_DIR / "status.json").unlink(missing_ok=True)
    pid = launch("record", ["scripts/record_lerobot.py", "--task", req.task, "--dataset", req.dataset,
                            "--episodes", req.episodes, "--seconds", req.seconds, "--reset", req.reset,
                            "--control-dir", RECORD_DIR,
                            # follower left far away (e.g. a session ended mid-weld): walk it slowly
                            *(["--max-diff", 180, "--align-deg-s", 15] if req.far_align else []),
                            *(["--hand-guard"] if req.hand_guard else []),
                            *(["--seam-marker"] if req.seam_marker else []),
                            *(["--seam-state"] if req.seam_state else [])])
    return {"ok": True, "pid": pid}


@app.post("/api/record/command")
def record_command(req: RecordCommand):
    if req.command not in ("save", "redo", "stop"):
        raise HTTPException(400, "unknown command")
    if not alive("record"):
        raise HTTPException(409, "녹화가 실행 중이 아닙니다")
    tmp = RECORD_DIR / "command.tmp"
    tmp.write_text(req.command)
    tmp.replace(RECORD_DIR / "command")
    return {"ok": True}


@app.post("/api/record/kill")
def record_kill():
    pid = pid_of("record")
    if not alive("record") or pid is None:
        raise HTTPException(409, "녹화가 실행 중이 아닙니다")
    os.kill(pid, signal.SIGINT)
    return {"ok": True}


@app.post("/api/rollout/start")
def rollout_start(req: RolloutStart):
    if req.weave_joint not in ("wrist_flex", "wrist_yaw", "wrist_roll"):
        raise HTTPException(400, "위빙 관절은 wrist_flex / wrist_yaw / wrist_roll")
    common = ["--seconds", req.seconds, "--weave-deg", req.weave_deg, "--weave-hz", req.weave_hz,
              "--weave-joint", req.weave_joint,
              # same rule as recording: far from the start pose -> only with the slow option
              *(["--ramp-deg-s", 15] if req.far_align else ["--max-start-gap", 90]),
              *(["--approach"] if req.approach else []),
              *(["--light-match"] if req.light_match else [])]
    if req.auto_plate:
        if problems := weld_config()["problems"]:  # 판별 정책 폴더·시작 자세가 모두 있어야 시작
            raise HTTPException(400, "config/weld_policies.json — " + "; ".join(problems))
        return {"ok": True, "pid": launch("rollout", ["scripts/rollout_lerobot.py", "--auto-plate", *common])}
    if not req.task.strip():
        raise HTTPException(400, "작업 문장을 입력하세요")
    allowed = {p["path"] for p in policies()}
    if req.policy not in allowed:
        raise HTTPException(400, "정책 폴더를 찾지 못했습니다")
    info = ROOT / "datasets" / req.dataset / "meta/info.json"
    if not NAME.match(req.dataset) or not info.exists():
        raise HTTPException(400, "시작 자세 데이터셋을 찾지 못했습니다")
    if json.loads(info.read_text())["total_episodes"] < 1:
        raise HTTPException(400, f"{req.dataset}에 저장된 에피소드가 없어 시작 자세를 구할 수 없습니다")
    pid = launch("rollout", ["scripts/rollout_lerobot.py", "--policy", req.policy, "--dataset", req.dataset,
                             "--task", req.task, *common])
    return {"ok": True, "pid": pid}


# ---------- 용접 시작: 판 종류별 정책 (config/weld_policies.json, weldbot/plate_select.py) ----------
def _start_dataset_ok(name):
    info = ROOT / "datasets" / name / "meta/info.json"
    return bool(NAME.match(name)) and info.exists() and json.loads(info.read_text())["total_episodes"] > 0


@app.get("/api/weld/config")
def weld_config():
    from weldbot.plate_select import LABELS, load_config
    cfg = load_config()
    problems = [f"{LABELS.get(k, k)}: 정책 폴더 없음" for k, e in cfg["plates"].items()
                if not (ROOT / e["policy"] / "model.safetensors").exists()]
    problems += [f"{LABELS.get(k, k)}: 시작 자세 데이터셋 {e['dataset']} 없음" for k, e in cfg["plates"].items()
                 if not _start_dataset_ok(e["dataset"])]
    return {**cfg, "labels": LABELS, "problems": problems}


class WeldPlate(BaseModel):
    plate: str
    policy: str


@app.post("/api/weld/config")
def weld_config_set(req: WeldPlate):
    """판 하나의 정책을 바꾼다. 시작 자세·작업 문장은 그 정책이 학습한 데이터셋에서 가져온다(_cut 은 원본)."""
    from weldbot.plate_select import load_config, save_config
    cfg = load_config()
    if req.plate not in cfg["plates"]:
        raise HTTPException(400, f"판 종류는 {', '.join(cfg['plates'])}")
    pol = next((p for p in policies() if p["path"] == req.policy), None)
    if pol is None:
        raise HTTPException(400, "정책 폴더를 찾지 못했습니다")
    ds = pol["trained_on"] or ""
    if not _start_dataset_ok(ds) and _start_dataset_ok(ds.removesuffix("_cut")):
        ds = ds.removesuffix("_cut")
    if not _start_dataset_ok(ds):
        raise HTTPException(400, f"이 정책의 학습 데이터셋({pol['trained_on']})이 없어 시작 자세를 구할 수 없습니다")
    import pandas as pd
    task = str(pd.read_parquet(ROOT / "datasets" / (pol["trained_on"] or ds) / "meta/tasks.parquet").index[0]) \
        if (ROOT / "datasets" / (pol["trained_on"] or ds) / "meta/tasks.parquet").exists() else cfg["plates"][req.plate]["task"]
    cfg["plates"][req.plate] = {"policy": req.policy, "dataset": ds, "task": task}
    save_config(cfg)
    return weld_config()


class HomeRequest(BaseModel):
    dataset: str = "real_tplate_v1"
    auto_plate: bool = False   # :8790 "초기 설정": YOLO 판 판정 → 그 판 정책의 시작 자세


@app.post("/api/arm/home")
def arm_home(req: HomeRequest):
    if req.auto_plate:
        if problems := weld_config()["problems"]:
            raise HTTPException(400, "config/weld_policies.json — " + "; ".join(problems))
        return {"ok": True, "pid": launch("home", ["scripts/arm_home.py", "--auto-plate"])}
    info = ROOT / "datasets" / req.dataset / "meta/info.json"
    if not NAME.match(req.dataset) or not info.exists() or json.loads(info.read_text())["total_episodes"] < 1:
        raise HTTPException(400, "시작 자세를 구할 데이터셋이 없습니다")
    return {"ok": True, "pid": launch("home", ["scripts/arm_home.py", "--dataset", req.dataset])}


@app.post("/api/arm/home/stop")
def arm_home_stop():
    pid = pid_of("home")
    if not alive("home") or pid is None:
        raise HTTPException(409, "원위치 이동 중이 아닙니다")
    os.kill(pid, signal.SIGINT)  # the goal stops advancing; torque stays on
    return {"ok": True}


@app.post("/api/arm/torque-off")
def arm_torque_off():
    """Follower torque off (scripts/arm_torque.py). The arm falls under gravity: the caller confirms first."""
    return {"ok": True, "pid": launch("torque", ["scripts/arm_torque.py", "--off"])}


@app.post("/api/rollout/stop")
def rollout_stop():
    pid = pid_of("rollout")
    if not alive("rollout") or pid is None:
        raise HTTPException(409, "로봇 실행 중이 아닙니다")
    os.kill(pid, signal.SIGINT)
    return {"ok": True}


class TrimRequest(BaseModel):
    dataset: str


@app.post("/api/dataset/trim")
def trim_dataset(req: TrimRequest):
    """Make <name>_cut for training: cut 1 s after the laser goes off, drop failed episodes."""
    if not NAME.match(req.dataset) or not (ROOT / "datasets" / req.dataset / "meta/info.json").exists():
        raise HTTPException(400, "데이터셋을 찾지 못했습니다")
    if alive("trim"):
        raise HTTPException(409, "정리 작업이 이미 진행 중입니다")
    status = {}
    try:
        status = json.loads((RECORD_DIR / "status.json").read_text())
    except (OSError, ValueError):
        pass
    if alive("record") and status.get("dataset") == req.dataset:
        raise HTTPException(409, "이 데이터셋을 녹화하는 중입니다. 세션을 끝낸 뒤 정리하세요")
    STATE.mkdir(parents=True, exist_ok=True)
    log = open(STATE / "trim.log", "w", encoding="utf-8")
    job = subprocess.Popen([str(PY), "scripts/trim_episodes.py", req.dataset, "--replace"], cwd=ROOT,
                           stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                           env={**os.environ, "PYTHONUNBUFFERED": "1", "SVT_LOG": "1"})
    jobs["trim"] = job
    pid_file("trim").write_text(str(job.pid))
    return {"ok": True, "target": f"{req.dataset}_cut"}


REF_DIR = STATE / "reference"
_ranking = {}


def reference_candidates(dataset):
    """Demos ranked by how close the laser came on to the detected seam start (best ghost first)."""
    if dataset in _ranking:
        return _ranking[dataset]
    labels_path = ROOT / "outputs/seam_endpoints" / f"{dataset}.json"
    if not labels_path.exists():
        return []
    import cv2
    import numpy as np
    from weldbot.seam_endpoint import SeamDetector
    det, rows = SeamDetector(), []
    for ep, lab in json.loads(labels_path.read_text()).items():
        frame = cv2.imread(str(ROOT / "outputs/seam_endpoints" / dataset / f"ep{int(ep):03d}_frame0.png"))
        if "start" not in lab or frame is None:
            continue
        d = det.detect(frame[..., ::-1])
        dist = float(np.hypot(*(np.array(lab["start"]) - np.array(d["right"]))))
        if dist < 60:
            rows.append({"dataset": dataset, "episode": int(ep), "start_px": round(dist, 1),
                         "laser_on_s": round(lab["start_frame"] / 30, 1)})
    _ranking[dataset] = sorted(rows, key=lambda r: r["start_px"])
    return _ranking[dataset]


@app.get("/api/reference")
def reference_list():
    ready = []
    for meta in sorted(REF_DIR.glob("*/meta.json")):
        try:
            ready.append({"name": meta.parent.name, **json.loads(meta.read_text())})
        except ValueError:
            pass
    return {"candidates": reference_candidates("real_tplate_v1")[:8], "ready": ready,
            "preparing": alive("ref"), "log": log_tail("ref", 3)}


class RefRequest(BaseModel):
    dataset: str
    episode: int = Field(ge=0)


@app.post("/api/reference/prepare")
def reference_prepare(req: RefRequest):
    if not NAME.match(req.dataset) or not (ROOT / "datasets" / req.dataset / "meta/info.json").exists():
        raise HTTPException(400, "데이터셋을 찾지 못했습니다")
    if alive("ref"):
        raise HTTPException(409, "참고 영상을 준비하는 중입니다")
    STATE.mkdir(parents=True, exist_ok=True)
    log = open(STATE / "ref.log", "w", encoding="utf-8")
    job = subprocess.Popen([str(PY), "scripts/make_reference.py", req.dataset, str(req.episode)], cwd=ROOT,
                           stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    jobs["ref"] = job
    pid_file("ref").write_text(str(job.pid))
    return {"ok": True}


@app.get("/reference/{name}/{role}/{index}.jpg")
def reference_frame(name: str, role: str, index: int):
    if not NAME.match(name) or role not in ("top", "wrist") or not 0 <= index < 100000:
        raise HTTPException(404)
    path = REF_DIR / name / role / f"{index:05d}.jpg"
    if not path.exists():
        raise HTTPException(404)
    return FileResponse(path, headers={"Cache-Control": "max-age=86400"})


@app.post("/api/dataset/delete-episode")
def delete_episode(req: DeleteEpisode):
    """Safe delete (docs/EPISODE_COLLECTION.md): write to a new folder, check, then swap names."""
    if alive("record") or alive("rollout"):
        raise HTTPException(409, "녹화·실행 중에는 삭제할 수 없습니다")
    if not NAME.match(req.dataset):
        raise HTTPException(400, "bad dataset name")
    root = ROOT / "datasets" / req.dataset
    info = json.loads((root / "meta/info.json").read_text())
    if req.episode >= info["total_episodes"]:
        raise HTTPException(400, f"에피소드는 0~{info['total_episodes'] - 1}")
    if info["total_episodes"] == 1:  # lerobot cannot delete the only episode: set the dataset aside
        backup = root.with_name(f".{root.name}_before_delete_{time.strftime('%Y%m%d_%H%M%S')}")
        root.rename(backup)
        return {"ok": True, "episodes": 0, "backup": str(backup.relative_to(ROOT))}
    new_root = root.with_name(root.name + "_new")
    shutil.rmtree(new_root, ignore_errors=True)
    result = subprocess.run([str(ROOT / ".venv/bin/lerobot-edit-dataset"), f"--repo_id=weldbot/{req.dataset}",
                             f"--root={root}", f"--new_root={new_root}", "--operation.type=delete_episodes",
                             f"--operation.episode_indices=[{req.episode}]"],
                            cwd=ROOT, capture_output=True, text=True, timeout=600)
    try:
        new_info = json.loads((new_root / "meta/info.json").read_text())
    except OSError:
        raise HTTPException(500, "삭제 실패: " + result.stderr[-400:])
    if new_info["total_episodes"] != info["total_episodes"] - 1:
        shutil.rmtree(new_root, ignore_errors=True)
        raise HTTPException(500, "삭제 결과 개수가 맞지 않아 원본을 유지합니다")
    backup = root.with_name(f".{root.name}_before_delete_{time.strftime('%Y%m%d_%H%M%S')}")
    root.rename(backup)
    new_root.rename(root)
    return {"ok": True, "episodes": new_info["total_episodes"], "backup": str(backup.relative_to(ROOT))}


if __name__ == "__main__":
    import uvicorn
    host = os.environ.get("WELDBOT_GUI_HOST", "127.0.0.1")
    port = int(os.environ.get("WELDBOT_GUI_PORT", "8780"))
    print(f"http://{host}:{port}", flush=True)
    uvicorn.run(app, host=host, port=port, log_level="warning")
