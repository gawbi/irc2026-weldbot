"""E62: 손목 카메라 브래킷 설계 탐색 — 손목 요 링크 구멍 2개에서 브래킷을 어느 방향(dir)·높이(up)·후퇴(back)로 낼지.
평가(공작물 4종 계획의 용접 구간 프레임 표본):
 - 용접점 가시: 토치 아래 용접점이 화면 안(가장자리 10% 제외) + 카메라→점 광선이 로봇에 안 가림
 - 앞쪽 가시: 진행 방향 10~40 mm 앞 용접선 점들의 가시 비율(용접선 추적·품질 감시용)
 - 가림 비율: 화면 중 로봇(팔·그리퍼·토치)이 차지하는 비율(분할 렌더)
 - 충돌: 카메라 몸체가 공작물·테이블과 닿는 프레임 수(전 구간)
결과: experiments/E62_wristcam_mount.json"""
import itertools, json, os, sys
from multiprocessing import Pool
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
sys.path.insert(0, ".")

DIRS = [0, 45, 90, 135, 180, 225, 270, 315]
UPS = [30, 45, 60, 80]
BACKS = [0, 20]


def plans():
    import numpy as np
    import weldbot  # noqa
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.weld_planner import WeldPlanner, WeldParams
    out = []
    for kind in ["fillet", "lap", "butt", "circle"]:
        wp = make_workpiece(kind)
        m = build_model(wp, save=False, wristcam=False)
        p = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
        out.append((kind, p.q, np.array([ph == "weld" for ph in p.phase]), p.tip, p.axis, p.params.standoff_mm / 1000))
    return out


def evaluate(cfg_tuple):
    d_deg, up, back = cfg_tuple
    import numpy as np, mujoco
    import weldbot  # noqa
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.weld_planner import WeldPlanner
    res = {"dir_deg": d_deg, "up_mm": up, "back_mm": back, "tip_vis": [], "ahead_vis": [], "occl": [], "collide_frames": 0, "frames": 0}
    robot_bodies = None
    for kind, Q, weld, TIP, AX, so in PLANS:
        wp = make_workpiece(kind)
        m = build_model(wp, save=False, wristcam={"bracket": {"dir_deg": d_deg, "up_mm": up, "back_mm": back}, "ignore_calibration": True})
        d = mujoco.MjData(m)
        pl = WeldPlanner(m, HOME_Q)
        cam = m.camera("wrist_cam_real").id
        W, H = 320, 240
        r = mujoco.Renderer(m, H, W); r.enable_segmentation_rendering()
        robot = set(m.body(n).id for n in ["shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_flex_link",
                                            "wrist_yaw_link", "gripper_link", "jaw_link", "torch"])
        idx = np.where(weld)[0]
        for k in idx[:: max(1, len(idx) // 6)][:6]:
            d.qpos[:6] = Q[k]; mujoco.mj_forward(m, d)
            Rc = d.cam_xmat[cam].reshape(3, 3); pc = d.cam_xpos[cam]
            f = 0.5 * H / np.tan(np.deg2rad(m.cam_fovy[cam]) / 2)

            def visible(pt):
                v = Rc.T @ (pt - pc)
                if v[2] >= -1e-3:
                    return False
                u_, w_ = f * v[0] / -v[2] + W / 2, -f * v[1] / -v[2] + H / 2
                if not (0.1 * W < u_ < 0.9 * W and 0.1 * H < w_ < 0.9 * H):
                    return False
                dirv = pt - pc; dist = np.linalg.norm(dirv); dirv /= dist
                gid = np.zeros(1, np.int32)
                dd = mujoco.mj_ray(m, d, pc, dirv, None, 1, -1, gid)
                return not (gid[0] >= 0 and dd < dist - 0.003 and m.geom_bodyid[gid[0]] in robot)
            ax = AX[k] / np.linalg.norm(AX[k]); dep = TIP[k] + so * ax
            res["tip_vis"].append(visible(dep))
            # 진행 방향: 다음 프레임들의 팁 이동 방향
            k2 = min(k + 25, len(TIP) - 1); tdir = TIP[k2] - TIP[k]; tdir = tdir / (np.linalg.norm(tdir) + 1e-9)
            ah = [visible(dep + s * tdir) for s in (0.01, 0.02, 0.03, 0.04)]
            res["ahead_vis"].append(float(np.mean(ah)))
            r.update_scene(d, camera=cam); seg = r.render()
            gids = seg[:, :, 0]; valid = gids >= 0
            bod = np.where(valid, m.geom_bodyid[np.clip(gids, 0, m.ngeom - 1)], -1)
            res["occl"].append(float(np.isin(bod, list(robot)).mean()))
            res["frames"] += 1
        for k in range(0, len(Q), 8):
            hits = [h for h in pl.collisions(Q[k]) if "wrist_cam" in h]
            res["collide_frames"] += bool(hits)
        r.close()
    out = {k: (float(np.mean(v)) if isinstance(v, list) else v) for k, v in res.items()}
    out["score"] = out["tip_vis"] * 0.5 + out["ahead_vis"] * 0.3 + (1 - out["occl"]) * 0.2 - (0.5 if out["collide_frames"] else 0)
    return out


def init():
    global PLANS
    PLANS = plans()


if __name__ == "__main__":
    grid = list(itertools.product(DIRS, UPS, BACKS))
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 12, initializer=init) as pool:
        rows = pool.map(evaluate, grid)
    rows.sort(key=lambda r: -r["score"])
    json.dump(rows, open("experiments/E62_wristcam_mount.json", "w"), ensure_ascii=False, indent=1)
    for r in rows[:12]:
        print(f"dir {r['dir_deg']:3d}° up {r['up_mm']:2d} back {r['back_mm']:2d} | 용접점 {r['tip_vis']:.2f} 앞쪽 {r['ahead_vis']:.2f} 가림 {r['occl']:.2f} 충돌프레임 {r['collide_frames']} | {r['score']:.3f}")
    print("worst:", [(r['dir_deg'], r['up_mm'], r['back_mm'], round(r['score'], 2)) for r in rows[-3:]])
