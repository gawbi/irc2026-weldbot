"""E76: 다중 작업·다중 위치 정책 평가(MuJoCo 폐루프) — 도커에서 실행. ACT·Diffusion·SmolVLA·π0.5 와 전문가(계획기) 공통.

scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/eval_vla.py --ckpt outputs/vla_smolvla/checkpoints/last/pretrained_model --per-task 3 --holdout 2

작업 8가지(이음 4 × 직선/지그재그) × 위치 두 묶음:
  in      : 학습과 같은 범위의 새 위치(학습 시드와 다른 난수) — 보간
  holdout : 학습에서 뺀 구석(x ≥ 0.31, y ≥ 0.04) — 외삽
관측 = 관절 7 + 진행 시계 + 용접선 시작·중간·끝 xy(정답 + 0.8 mm 잡음 = 손목 스캔 정확도 수준) + 영상 2 + 언어 지시.
지표: coverage(용접선 중 증착점이 2 mm 안을 지난 비율), lateral(용접선 근처 증착점의 평균 거리),
      weave_ok(지시와 맞는 비드: 횡방향 흔들림(1 s 이동평균 제거 후 표준편차) > 0.8 mm 면 지그재그 — 전문가 직선 0.03~0.44, 지그재그 1.24~1.93),
      success = coverage ≥ 0.8 + weave_ok + 충돌 없음.
E79 강건성 옵션:
  --rand K     : 조명·판 색·카메라 무작위화(weldbot/domain_rand; 에피소드별 고정 난수라 위치 표본은 그대로)
  --push-mm X  : 용접 중간에 토치 끝을 용접선 수직(수평) 방향으로 X mm 0.4 s 밀었다 놓음(외란, IK 로 관절 명령 변환). post_push_mm = 놓고 0.5~2 s 뒤
                 증착점의 용접선 거리 평균(복구 능력). 위빙 지표는 밀린 구간 ±1 s 를 빼고 계산.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.getcwd())
import weldbot  # noqa: F401
import numpy as np

from weldbot.domain_rand import randomize
from weldbot.render import CamRenderer
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.weld_planner import DT, WeldParams, WeldPlanner, plan_with_fallback

sys.path.insert(0, os.path.join(os.getcwd(), "scripts"))
from gen_demos_multi import KINDS, WEAVES, in_holdout, sample_pose, seam_obs, task_text  # noqa: E402

T_REF = 400.0
DELTA = False   # 체크포인트의 학습 데이터 이름에 'delta' 가 있으면 True(main 에서 설정)
IK_AXIS_W = 1.0
ORACLE_IK = False   # --oracle-ik: 전문가 행동을 IK 로 다시 풀어 실행(표현 검증)
RAND, PUSH_MM = 0.0, 0.0   # --rand, --push-mm (E79)
SEAMFRAME = False   # 'seamframe' 이면 True: 상태·행동이 용접선 좌표계 토치 끝 위치·축(E77) → IK 로 관절각
# 정책이 기대하는 카메라 이름(학습 때 --rename_map 과 같게): 정면, 손목
CAM_KEYS = ["observation.images.front", "observation.images.wrist"]
RENAME = {"smolvla": ["observation.images.camera1", "observation.images.camera2"],
          "pi05": ["observation.images.base_0_rgb", "observation.images.left_wrist_0_rgb"]}


def dense(points, step=0.001):
    P = np.asarray(points, float)
    out = [P[0]]
    for a, b in zip(P[:-1], P[1:]):
        n = max(1, int(np.linalg.norm(b - a) / step))
        out += [a + (b - a) * (k / n) for k in range(1, n + 1)]
    return np.array(out)


def seam_dist(D, seam_pts):
    P = np.asarray(seam_pts, float); D = np.asarray(D, float)
    dist = np.full(len(D), np.inf)
    for a_, b_ in zip(P[:-1], P[1:]):
        ab = b_ - a_; t = np.clip(((D - a_) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        dist = np.minimum(dist, np.linalg.norm(D - (a_ + t[:, None] * ab), axis=1))
    return dist


def metrics(dep, seam_pts, weave, skip=None):
    S = dense(seam_pts)
    D = np.asarray(dep, float)
    if len(D) == 0:
        return {"coverage": 0.0, "lateral_mm": None, "weave_ok": False}
    dist = seam_dist(D, seam_pts)                         # 증착점 → 용접선(선분까지 정확한 거리; 점 근사는 최대 1 mm 부풀림)
    near = dist < 0.006
    cov = np.min(np.linalg.norm(S[:, None, :] - D[None, near, :], axis=2), axis=1) < 0.002 if near.any() else np.zeros(len(S), bool)
    lat = float(dist[near].mean()) * 1000 if near.any() else None
    # 위빙 = '흔들림' 크기: 용접선 근처 증착점의 부호 있는 횡오프셋에서 1 s 이동평균(천천히 변하는 빗나감)을 뺀 나머지의 표준편차.
    # (처음 지표는 평균 거리 > 0.8 mm 였는데, 옆으로 3 mm 빗나간 직선 비드를 위빙으로 판정하는 문제가 있었음 — E76 SmolVLA)
    osc = None
    nw = near & ~skip if skip is not None else near             # 외란 구간은 위빙 판정에서 뺌
    if nw.sum() > 40:
        k = np.where(nw)[0]
        idx = np.argmin(np.linalg.norm(D[k][:, None, :] - S[None, :, :], axis=2), axis=1)
        tang = np.gradient(S, axis=0)[idx]; tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
        nrm = np.cross(tang, [0, 0, 1.0]); nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
        sl = np.sum((D[k] - S[idx]) * nrm, axis=1)                 # 수평 횡방향 부호 있는 오프셋
        w = 25                                                      # 25 프레임 = 1 s
        trend = np.convolve(np.pad(sl, (w // 2, w // 2), mode="edge"), np.ones(w) / w, mode="valid")[:len(sl)]
        osc = float(np.std(sl - trend)) * 1000
    woven = osc is not None and osc > 0.8          # 전문가: 직선 0.03~0.44, 지그재그 1.24~1.93 mm
    return {"coverage": round(float(cov.mean()), 3), "lateral_mm": round(lat, 2) if lat is not None else None,
            "weave_osc_mm": round(osc, 2) if osc is not None else None,
            "weave_ok": bool(woven == (weave != "none"))}


def run(policy, pre, post, kind, weave, pose, frames, rng, n_action_steps, ep=0, seed=0):
    if policy is not None:
        import torch
    wp = make_workpiece(kind, **pose)
    m = build_model(wp, save=False, wristcam=False)
    if RAND > 0:                                          # 에피소드별 별도 난수(주 난수를 안 써서 위치 표본이 비교 실험과 같음)
        randomize(m, wp, np.random.default_rng([seed, ep]), RAND)
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, 160, 128)
    task = task_text(kind, weave)
    expert_q = None
    planner = WeldPlanner(m, HOME_Q)
    plan = plan_with_fallback(planner, wp.seams, WeldParams(travel_speed_mm_s=10.0, weave=weave))
    so = seam_obs(wp.seams[0].points, plan.params.reverse) + rng.normal(0, 0.0008, 6).astype(np.float32)
    if SEAMFRAME:
        from to_lerobot_seamframe import seam_frame
        P = np.asarray(wp.seams[0].points, float).copy()
        P[:, :2] += rng.normal(0, 0.0008, 2)               # 스캔 오차(0.8 mm) — 평행 이동
        s_f, R_f, mid_f, e_f = seam_frame(P, plan.params.reverse)
        mid_l, end_l = R_f.T @ (mid_f - s_f), R_f.T @ (e_f - s_f)
    push_f, push_dq = -1, np.zeros(6)
    if PUSH_MM > 0:                                       # 용접 중간 프레임에 어깨 회전으로 옆으로 밀기
        ks = np.where(plan.arc)[0]
        push_f = int(ks[len(ks) // 2]) // 2
        qk = plan.q[min(2 * push_f, len(plan.q) - 1)]       # 그 시점 계획 자세에서 토치 끝을 용접선 수직(수평) 방향으로 X mm 옮긴 자세
        tw0, aw0, _ = planner.kin.fk(qk)
        S_ = dense(wp.seams[0].points); j_ = int(np.argmin(np.linalg.norm(S_ - tw0, axis=1)))
        tg = S_[min(j_ + 1, len(S_) - 1)] - S_[max(j_ - 1, 0)]; nv = np.cross(tg, [0, 0, 1.0]); nv /= np.linalg.norm(nv)
        sgn = np.random.default_rng([seed, ep, 7]).choice([-1, 1])
        push_dq = planner.kin.solve(tw0 + sgn * PUSH_MM / 1000 * nv, aw0, qk.copy(), w_axis=50.0, maxiter=80).q - qk
    if policy is None:
        expert_q = plan.q
    else:
        policy.reset()
    integ = np.zeros(6)
    dep, col = [], 0
    robot = set(m.body(n).id for n in ["upper_arm_link", "lower_arm_link", "wrist_flex_link", "wrist_yaw_link", "gripper_link", "jaw_link"])
    t0 = time.time()
    for f in range(frames):
        if expert_q is not None:
            q_des = expert_q[min(2 * f + 2, len(expert_q) - 1)]
            if ORACLE_IK:                                   # 정답 관절각 → 토치 끝 위치·축 → IK(용접선 좌표계 실행 경로 검증, E77)
                tw, aw, _ = planner.kin.fk(q_des)
                q_des = planner.kin.solve(tw, aw, sim.q[:6].copy(), w_axis=IK_AXIS_W, w_smooth=20.0, q_prev=sim.q[:6].copy(), maxiter=60).q
        else:
            if SEAMFRAME:
                tp_, ax_, _ = planner.kin.fk(sim.q[:6])
                st_ = np.concatenate([R_f.T @ (tp_ - s_f), R_f.T @ ax_, [f / T_REF], mid_l[:2], end_l[:2]])
            else:
                st_ = np.concatenate([sim.q, [f / T_REF], so])
            obs = {"observation.state": torch.tensor(st_, dtype=torch.float32)[None],
                   CAM_KEYS[0]: torch.from_numpy(cam.render(sim.d, "demo_cam")).permute(2, 0, 1)[None].float() / 255,
                   CAM_KEYS[1]: torch.from_numpy(cam.render(sim.d, "wrist_cam")).permute(2, 0, 1)[None].float() / 255,
                   "task": [task]}
            obs = pre(obs)
            with torch.inference_mode():
                act = policy.select_action(obs)
            act = post(act)
            q_des = act[0].detach().float().cpu().numpy()[:6].astype(float)
            if SEAMFRAME:                                   # 용접선 좌표계 → 월드 → IK(현재 자세에서 이어서)
                tw = s_f + R_f @ q_des[:3]; aw = R_f @ q_des[3:6]; aw /= max(np.linalg.norm(aw), 1e-9)
                q_des = planner.kin.solve(tw, aw, sim.q[:6].copy(), w_axis=IK_AXIS_W, w_smooth=20.0, q_prev=sim.q[:6].copy(), maxiter=60).q
            if DELTA:
                q_des = sim.q[:6] + q_des                  # 델타 행동: 그 순간 측정한 관절각에 더함(학습 라벨과 같은 정의)
        if push_f <= f < push_f + 10:
            q_des = q_des + push_dq
        for _ in range(2):
            q_cmd = q_des + sim.gravity_offset(q_des)
            integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
            sim.step_cmd(q_cmd + integ)
        p, a = sim.tip()
        dep.append(p + 0.012 * a)
        for i in range(sim.d.ncon):
            c = sim.d.contact[i]
            if c.dist < -0.002 and (m.geom_bodyid[c.geom1] in robot or m.geom_bodyid[c.geom2] in robot):
                col += 1
                break
    cam.close()
    skip = None
    if push_f >= 0:
        skip = np.zeros(len(dep), bool); skip[max(0, push_f - 25):push_f + 10 + 25] = True
    r = metrics(dep, wp.seams[0].points, weave, skip)
    if push_f >= 0:
        dd = seam_dist(dep, wp.seams[0].points) * 1000
        r["push_peak_mm"] = round(float(dd[push_f:push_f + 12].max()), 2)
        r["post_push_mm"] = round(float(dd[push_f + 10 + 12:push_f + 10 + 50].mean()), 2)
    r.update(kind=kind, weave=weave, pose={k: round(v, 3) for k, v in pose.items()}, collision_frames=col,
             dep=np.round(np.asarray(dep)[::2], 4).tolist(), seam=np.round(np.asarray(wp.seams[0].points), 4).tolist(),
             success=bool(r["coverage"] >= 0.8 and r["weave_ok"] and col == 0), wall_s=round(time.time() - t0, 1))
    return r


def summarize(rows):
    def agg(rr):
        cov = [r["coverage"] for r in rr]
        return {"n": len(rr), "success": round(float(np.mean([r["success"] for r in rr])), 3),
                "coverage": round(float(np.mean(cov)), 3), "weave_ok": round(float(np.mean([r["weave_ok"] for r in rr])), 3),
                "collision_eps": int(sum(r["collision_frames"] > 0 for r in rr)),
                **({"post_push_mm": round(float(np.median([r["post_push_mm"] for r in rr])), 2)} if "post_push_mm" in rr[0] else {})}
    out = {"all": agg(rows)}
    for split in ("in", "holdout"):
        rr = [r for r in rows if r["split"] == split]
        if rr:
            out[split] = agg(rr)
    for kind in KINDS:
        for weave in WEAVES:
            rr = [r for r in rows if r["kind"] == kind and r["weave"] == weave]
            if rr:
                out[f"{kind}/{weave}"] = agg(rr)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--expert", action="store_true")
    ap.add_argument("--oracle-ik", action="store_true", help="--expert 와 함께: 정답을 토치 끝 위치·축으로 바꿔 IK 로 실행")
    ap.add_argument("--per-task", type=int, default=3)
    ap.add_argument("--holdout", type=int, default=2, help="작업마다 학습에서 뺀 구석 위치 수")
    ap.add_argument("--frames", type=int, default=470)
    ap.add_argument("--n-action-steps", type=int, default=0, help="VLA 청크 중 몇 스텝을 실행하고 다시 추론할지(0=정책 기본값)")
    ap.add_argument("--seed", type=int, default=90000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--kinds", default=",".join(KINDS), help="평가할 이음 종류(쉼표)")
    ap.add_argument("--rand", type=float, default=0.0, help="화면 무작위화 세기(E79)")
    ap.add_argument("--push-mm", type=float, default=0.0, help="용접 중간 외란 크기 mm(E79)")
    ap.add_argument("--ik-axis-w", type=float, default=50.0, help="실행 IK 의 토치 축 가중치(용접선 좌표계·oracle-ik)")
    a = ap.parse_args()
    policy = pre = post = None
    globals()["ORACLE_IK"] = a.oracle_ik
    if not a.expert:
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors
        cfg = PreTrainedConfig.from_pretrained(a.ckpt)
        if a.n_action_steps > 0:
            cfg.n_action_steps = a.n_action_steps
            if getattr(cfg, "temporal_ensemble_coeff", None) is not None:
                cfg.temporal_ensemble_coeff = None
        policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg).to("cuda").eval()
        tc = json.load(open(os.path.join(a.ckpt, "train_config.json")))
        globals()["DELTA"] = "delta" in tc.get("dataset", {}).get("repo_id", "")
        globals()["SEAMFRAME"] = "seamframe" in tc.get("dataset", {}).get("repo_id", "")
        print("seam-frame actions:", SEAMFRAME)
        print("delta actions:", DELTA)
        steps = json.load(open(os.path.join(a.ckpt, "policy_preprocessor.json"))).get("steps", [])
        if cfg.type in RENAME and not any(st.get("registry_name") == "rename_observations_processor" for st in steps):
            CAM_KEYS[:] = RENAME[cfg.type]       # 전처리기에 이름 바꾸기가 없을 때만 직접(학습 --rename_map 이면 전처리기가 함)
        pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    rng = np.random.default_rng(a.seed)
    rows = []
    globals()["IK_AXIS_W"] = a.ik_axis_w
    globals()["RAND"], globals()["PUSH_MM"] = a.rand, a.push_mm
    for kind in [k for k in KINDS if k in a.kinds.split(",")]:
        for weave in WEAVES:
            for split, n in (("in", a.per_task), ("holdout", a.holdout)):
                for _ in range(n):
                    for _try in range(8):            # 전문가(계획기)도 못 푸는 배치는 공정하지 않으므로 다시 뽑음
                        pose = sample_pose(rng, kind, holdout=(split == "holdout"))
                        wp_ = make_workpiece(kind, **pose)
                        if plan_with_fallback(WeldPlanner(build_model(wp_, save=False, wristcam=False), HOME_Q), wp_.seams,
                                              WeldParams(travel_speed_mm_s=10.0, weave=weave)).report["ok"]:
                            break
                    r = run(policy, pre, post, kind, weave, pose, a.frames, rng, a.n_action_steps, ep=len(rows), seed=a.seed)
                    r["split"] = split
                    rows.append(r)
                    print(json.dumps({k: v for k, v in r.items() if k not in ("dep", "seam")}, ensure_ascii=False), flush=True)
    summ = summarize(rows)
    summ["ckpt"] = a.ckpt or "expert(planner)"
    print("SUMMARY", json.dumps(summ, ensure_ascii=False))
    json.dump({"summary": summ, "episodes": rows}, open(a.out, "w"), indent=1, ensure_ascii=False)
