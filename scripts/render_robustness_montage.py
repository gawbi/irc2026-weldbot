"""E71 강건성 몽타주 영상(발표·보고용): 용접봉·이음·판 위치/회전이 서로 다른 6 경우를 같은 계획기(재학습 없음)로
계획 → 물리 시뮬 실행 → 비드. 3×2 타일 → docs/media/robustness_montage.mp4.
각 타일 하단에 공구·이음·배치 표시. 실행: OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/render_robustness_montage.py
"""
import json, os, subprocess, sys
sys.path.insert(0, ".")
import weldbot  # noqa: F401  (EGL — mujoco 보다 먼저)
import numpy as np, cv2
from concurrent.futures import ProcessPoolExecutor

W, H, EVERY = 480, 360, 10          # 타일 크기, 프레임 간격(50 Hz 시뮬 10 스텝 = 0.2 s → 20 fps 재생 = 4배속)
CASES = [   # (공구, 이음, x0, y0, yaw°, 받침대 m) — E60/E68 에서 통과한 배치 중 서로 다른 것
    ("mock_torch", "fillet", 0.27, 0.00, 0, 0.0),
    ("mig_mini", "lap", 0.30, 0.04, 15, 0.0),
    ("smaw_26", "butt", 0.25, -0.04, -15, 0.0),
    ("tig_filler_16", "fillet", 0.29, -0.03, 10, 0.0),
    ("smaw_32", "fillet", 0.28, 0.03, -10, 0.09),
    ("mock_torch", "circle", 0.26, 0.02, 0, 0.0),
]
TMP = os.environ.get("MONTAGE_TMP", "/tmp/robust_montage")


def run_case(i):
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.tools import get_tool
    from weldbot.weld_planner import WeldParams, WeldPlanner, plan_with_fallback
    from weldbot.render import CamRenderer
    from weldbot.sim import SimRobot
    tool, kind, x0, y0, yaw, raise_ = CASES[i]
    t = get_tool(tool)
    wp = make_workpiece(kind, x0, y0, yaw)
    m = build_model(wp, save=False, tool=tool, base_raise=raise_)
    pl = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, WeldParams(**t.get("defaults", {})), HOME_Q)
    d = os.path.join(TMP, f"c{i}"); os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        os.remove(os.path.join(d, f))
    info = {"i": i, "tool": tool, "kind": kind, "length_mm": round(t["length"] * 1000), "x0": x0, "y0": y0, "yaw": yaw,
            "raise_mm": round(raise_ * 1000), "ok": bool(pl.report.get("ok")), "frames": 0,
            "reversed": bool(pl.report.get("auto_reversed"))}
    if not pl.report.get("ok"):
        info["issues"] = [str(x) for x in pl.report.get("issues", [])][:3]
        return info
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, W, H)
    import mujoco
    view = mujoco.MjvCamera()                         # 공작물마다 가까운 자유 시점(고정 demo_cam 은 멀어 비드가 1~2 px)
    view.type = mujoco.mjtCamera.mjCAMERA_FREE
    view.lookat[:] = [x0, y0, 0.02]; view.distance, view.azimuth, view.elevation = 0.42, 45.0, -50.0   # 시점 탐색: 4 경우 모두 이음이 보이는 각
    so = pl.params.standoff_mm / 1000
    bead, devs, n = [], [], [0]
    seam_pts = np.vstack([np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / 2e-4)))
                                     for a, b in zip(np.asarray(s.points)[:-1], np.asarray(s.points)[1:])]) for s in wp.seams])   # 0.2 mm 간격(직선 이음은 끝점만 저장)

    def on_step(k, q):
        if pl.arc[k]:
            p, a = sim.tip(); b = p + so * a; bead.append(b)
            devs.append(float(np.min(np.linalg.norm(seam_pts - b, axis=1))))
        if k % EVERY == 0:
            img = cam.render(sim.d, view, extra_points=bead[::2][-900:], point_size=0.0028)
            cv2.imwrite(f"{d}/f{n[0]:05d}.png", img[:, :, ::-1]); n[0] += 1
    sim.run_plan(pl, latency_steps=2, on_step=on_step)
    info.update(frames=n[0], bead_to_seam_median_mm=round(float(np.median(devs)) * 1000, 2) if devs else None)
    return info


def label(img, c):
    h = img.shape[0]
    cv2.rectangle(img, (0, h - 54), (img.shape[1], h), (0, 0, 0), -1)
    l1 = f"{c['tool']} {c['length_mm']} mm" + (f"  +riser {c['raise_mm']} mm" if c["raise_mm"] else "")
    l2 = f"{c['kind']}  x {c['x0']*1000:.0f}  y {c['y0']*1000:+.0f} mm  yaw {c['yaw']:+d} deg" + ("  (reversed)" if c["reversed"] else "")
    for j, s in enumerate((l1, l2)):
        cv2.putText(img, s, (10, h - 32 + j * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return img


if __name__ == "__main__":
    os.makedirs(TMP, exist_ok=True)
    with ProcessPoolExecutor(max_workers=6) as ex:
        res = list(ex.map(run_case, range(len(CASES))))
    print(json.dumps(res, ensure_ascii=False))
    json.dump(res, open("experiments/E71_robustness_montage.json", "w"), ensure_ascii=False, indent=1)
    ok = [c for c in res if c["ok"] and c["frames"]]
    nmax = max(c["frames"] for c in ok)
    out_dir = os.path.join(TMP, "tiled"); os.makedirs(out_dir, exist_ok=True)
    for f in os.listdir(out_dir):
        os.remove(os.path.join(out_dir, f))
    blank = np.zeros((H, W, 3), np.uint8)
    for k in range(nmax + 20):                       # 끝에 1초 정지
        tiles = []
        for c in res:
            if not (c["ok"] and c["frames"]):
                t = blank.copy()
                cv2.putText(t, f"{c['tool']} {c['kind']}: plan failed", (10, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)
                tiles.append(t); continue
            img = cv2.imread(f"{TMP}/c{c['i']}/f{min(k, c['frames'] - 1):05d}.png")
            tiles.append(label(img, c))
        grid = np.vstack([np.hstack(tiles[0:3]), np.hstack(tiles[3:6])])
        cv2.imwrite(f"{out_dir}/f{k:05d}.png", grid)
    out = "docs/media/robustness_montage.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "20", "-i", f"{out_dir}/f%05d.png", "-c:v", "libx264",
                    "-pix_fmt", "yuv420p", "-crf", "26", out], check=True)
    cv2.imwrite("docs/figures/robustness_montage_last.png", grid)
    print(out, nmax, "frames")
