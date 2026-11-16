"""E84: VLM(이음 종류 판정) 출력이 일정한가 — 같은 영상 반복 / 미세하게 다른 영상 / 정보 없는(검은) 영상.

vision.vlm_classify(온도 0, llama.cpp 슬롯 1) 를 그대로 호출. 비스듬 보조 카메라(oblique_cam, 테이블 환경) 렌더.
  .venv/bin/python scripts/eval_vlm_consistency.py --n 8
"""
import argparse, collections, io, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import numpy as np
import mujoco
from PIL import Image
from weldbot.domain_rand import _qmul, _rot
from weldbot.render import CamRenderer
from weldbot.scene import build_model, make_workpiece
from weldbot.vision import vlm_classify

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]


def render(kind, rng=None):
    wp = make_workpiece(kind, 0.27, 0.0, 0.0)
    m = build_model(wp, save=False, markers=True)
    if rng is not None:                                   # 미세 변화: 조명 ±20 %, 카메라 ±2 mm·±0.5°
        m.light_diffuse[:] *= rng.uniform(0.8, 1.2, (m.nlight, 1))
        c = m.camera("oblique_cam").id
        m.cam_pos[c] += rng.uniform(-0.002, 0.002, 3)
        m.cam_quat[c] = _qmul(m.cam_quat[c], _rot(rng.normal(size=3), math.radians(rng.uniform(-0.5, 0.5))))
    d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
    r = CamRenderer(m, 640, 480); img = r.render(d, "oblique_cam"); r.close()
    if rng is not None:                                   # 센서 잡음 + JPEG(75~95)
        img = np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
        b = io.BytesIO(); Image.fromarray(img).save(b, "JPEG", quality=int(rng.integers(75, 96))); img = np.array(Image.open(b))
    return img


def call(img):
    t = time.time(); v = vlm_classify(img); return v.get("joint_type"), float(v.get("confidence", 0) or 0), round(time.time() - t, 1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--n", type=int, default=8); a = ap.parse_args()
    out = {}
    for kind in ("fillet", "butt", "lap"):
        base = render(kind)
        same = [call(base) for _ in range(a.n)]
        rng = np.random.default_rng(84)
        pert = [call(render(kind, rng)) for _ in range(a.n)]
        out[kind] = {"same": same, "perturbed": pert}
        for tag, rr in (("같은 영상", same), ("미세 변화", pert)):
            cnt = collections.Counter(r[0] for r in rr); confs = [r[1] for r in rr]
            print(f"{kind:6s} {tag}: 답 {dict(cnt)}  정답률 {cnt.get(kind, 0)}/{len(rr)}  확신도 {min(confs):.2f}~{max(confs):.2f}  {np.mean([r[2] for r in rr]):.1f}s/회", flush=True)
    black = np.full((480, 640, 3), 12, np.uint8)
    out["black"] = [call(black) for _ in range(4)]
    print("검은 영상(정보 없음):", [r[:2] for r in out["black"]])
    json.dump(out, open("experiments/E84_vlm_consistency.json", "w"), indent=1, ensure_ascii=False)
