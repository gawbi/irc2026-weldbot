"""E55c: 자율 감시의 '카메라 기반 새 공작물 감지' — 카메라 장치만 이미지 파일로 대체(E51 방식).
상단 카메라(위치) + 경사 카메라(종류, VLM) → 트윈 동기화.
빈 지그 → (임무 없어야 함) → 필릿 올림 → 자동 임무 → 같은 공작물 유지(재임무 없어야 함) → 겹치기로 교체 → 자동 임무
→ 지그 비움 → 같은 겹치기를 같은 자리에 → 자동 임무(공장 라인 반복 투입).
별도 서버(:8766, WELDBOT_CAMERA_IMAGE)로 실행해 주 서버에 영향 없음."""
import json, os, shutil, subprocess, sys, time
import numpy as np, cv2
sys.path.insert(0, ".")
import weldbot  # noqa
import mujoco, httpx
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import build_model, make_workpiece

PORT = int(os.environ.get("E55C_PORT", "8766"))
BACKEND = sys.argv[1] if len(sys.argv) > 1 else "builtin"   # openclaw 는 게이트웨이가 :8765 를 부르므로 E55C_PORT=8765(주 서버 정지 후)
FRAME = os.path.abspath("experiments/E55c_camera_frame.png")
OBL = os.path.abspath("experiments/E55c_oblique_frame.png")
TMP = FRAME + ".tmp.png"
CAL = "config/camera_calibration.json"
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
MOUNT = ([0.007, -0.009, 0.004], [1, 0.4, 0.2], 2.5)


def render(wp):
    m = build_model(wp, save=False, markers=True); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q
    cid = m.camera("top_cam").id
    m.cam_pos[cid] = m.cam_pos[cid] + np.asarray(MOUNT[0])
    dq = np.zeros(4); ax = np.asarray(MOUNT[1], float)
    mujoco.mju_axisAngle2Quat(dq, ax / np.linalg.norm(ax), np.deg2rad(MOUNT[2]))
    q = np.zeros(4); mujoco.mju_mulQuat(q, m.cam_quat[cid].copy(), dq); m.cam_quat[cid] = q
    mujoco.mj_forward(m, d)
    K, _, _ = camera_matrices(m, d, "top_cam", 640, 480)
    r = CamRenderer(m, 640, 480)
    return r.render(d, "top_cam"), K, r.render(d, "oblique_cam")


def put(wp):           # '실제' 장면을 두 카메라로 찍어 원자적 교체(서버가 반쯤 쓴 파일을 읽지 않게)
    top, _, obl = render(wp)
    cv2.imwrite(TMP, obl[:, :, ::-1]); os.replace(TMP, OBL)
    cv2.imwrite(TMP, top[:, :, ::-1]); os.replace(TMP, FRAME)


assert not os.path.exists(CAL), "실물 카메라 보정 파일이 이미 있음 — 덮어쓰지 않음"
img, K, _ = render(make_workpiece("fillet"))
put(make_workpiece("fillet"))
out = subprocess.run([sys.executable, "scripts/calibrate_camera.py", "--image", FRAME, "--K", json.dumps(np.array(K).tolist())],
                     capture_output=True, text=True)
print(out.stdout.strip()[-200:])
env = {**os.environ, "WELDBOT_CAMERA_IMAGE": FRAME, "WELDBOT_OBLIQUE_CAMERA": OBL, "PORT": str(PORT),
       "WELDBOT_API": f"http://127.0.0.1:{PORT}"}
srv = subprocess.Popen(["bash", "scripts/run_server.sh"], env=env, stdout=open("experiments/E55c_server.log", "w"),
                       stderr=subprocess.STDOUT, start_new_session=True)
c = httpx.Client(base_url=f"http://127.0.0.1:{PORT}", timeout=120)
timeline, t0 = [], time.time()
try:
    for _ in range(60):
        try:
            c.get("/api/status"); break
        except Exception:
            time.sleep(1)
    def note(msg):
        timeline.append((round(time.time() - t0, 1), msg)); print(timeline[-1], flush=True)
    def missions():
        return c.get("/api/auto/status").json()["missions"]
    def wait_mission(n, timeout=400):
        while time.time() - t0 < timeout + 600:
            st = c.get("/api/auto/status").json()
            if st["missions"] >= n and st["state"] == "watching":
                return st["last"]
            time.sleep(2)
    def twin():
        return c.get("/api/status").json()["workpiece"]["kind"]
    put(None); note("[사람] 지그 비움")
    c.post("/api/workpiece", json={"kind": "fillet"})   # 트윈 초기값(지그 CAD) — 이후는 카메라가 동기화
    print(c.post("/api/auto/start", json={"loop": True, "target": "sim", "backend": BACKEND}).json())
    time.sleep(15); note(f"빈 지그 15 s 후 임무 수 {missions()} (기대 0)")
    empty_ok = missions() == 0
    put(make_workpiece("fillet", x0=0.275, y0=0.008, yaw_deg=4)); note("[사람] 필릿 공작물 올림 (x0=0.275, y0=0.008, yaw=4°)")
    m1 = wait_mission(1); note(f"임무 1 완료: {m1['wall_s']} s, 트윈={twin()}")
    time.sleep(15); same_ok = missions() == 1; note(f"같은 공작물 15 s 유지 후 임무 수 {missions()} (기대 1)")
    LAP = dict(x0=0.268, y0=-0.01, yaw_deg=-5)
    put(make_workpiece("lap", **LAP)); note("[사람] 겹치기 공작물로 교체 (x0=0.268, y0=-0.010, yaw=-5°)")
    m2 = wait_mission(2); note(f"임무 2 완료: {m2['wall_s']} s, 트윈={twin()}")
    put(None); note("[사람] 용접된 공작물 치움")
    time.sleep(16)
    put(make_workpiece("lap", **LAP)); note("[사람] 같은 겹치기 부품을 같은 자리에")
    m3 = wait_mission(3); note(f"임무 3 완료: {m3['wall_s']} s, 트윈={twin()}")
    c.post("/api/auto/stop")
    ev = [e["msg"] for e in c.get("/api/status").json()["events"] if e["kind"] in ("auto", "vision", "plan", "inspect")]
    res = {"empty_no_mission": empty_ok, "same_no_rerun": same_ok, "timeline": timeline,
           "missions": [m1, m2, m3], "events": ev[-40:]}
    json.dump(res, open(f"experiments/E55c_autonomy_camera{'' if BACKEND == 'builtin' else '_' + BACKEND}.json", "w"), ensure_ascii=False, indent=1)
    for e in ev: print("  ", e[:170])
    for m in (m1, m2, m3): print("\n임무", m["n"], m["wall_s"], "s:", m["reply"][:400])
finally:
    os.killpg(srv.pid, 15)
    os.remove(CAL)                               # 합성 보정 파일 제거(실물 보정과 혼동 방지)
    print("cleanup: 보정 파일 제거, 시험 서버 종료")
