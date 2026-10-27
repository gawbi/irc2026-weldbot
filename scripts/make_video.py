"""시뮬레이션 용접 영상 → docs/media/weld_<kind>.mp4 (+ 미리보기 GIF)

계획 → 물리 시뮬(실기와 같은 제어: 선행 6·중력FF·외부루프)을 25 fps 로 렌더링하고 비드 증착을 누적 표시.
  python scripts/make_video.py --kind fillet --weave zigzag
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import cv2
import mujoco
import numpy as np

from weldbot.render import CamRenderer
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.weld_planner import DT, WeldParams, WeldPlanner

PHASE_KO = {"move": "접근 이동", "approach": "토치 접근", "preflow": "가스 프리플로우", "arc_start": "아크 시작", "weld": "용접",
            "crater": "크레이터 처리", "retract": "후퇴", "home": "홈 복귀"}


def cam(lookat, dist, az, el):
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = lookat
    c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def put_text(img, text, org, scale=0.8, color=(255, 255, 255)):
    # OpenCV 기본 폰트는 한글 미지원 → PIL 로 그림
    from PIL import Image, ImageDraw, ImageFont
    pil = Image.fromarray(img)
    dr = ImageDraw.Draw(pil)
    font = None
    for f in ["/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
              "/usr/share/fonts/truetype/noto/NotoSansCJK-Bold.ttc"]:
        if os.path.exists(f):
            font = ImageFont.truetype(f, int(32 * scale))
            break
    font = font or ImageFont.load_default()
    x, y = org
    dr.text((x + 2, y + 2), text, font=font, fill=(0, 0, 0))
    dr.text((x, y), text, font=font, fill=color)
    return np.array(pil)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind", default="fillet")
    ap.add_argument("--weave", default="zigzag")
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--W", type=int, default=960)
    ap.add_argument("--H", type=int, default=540)
    a = ap.parse_args()
    wp = make_workpiece(a.kind)
    m = build_model(wp, save=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(weave=a.weave, travel_speed_mm_s=a.speed))
    sim = SimRobot(m, HOME_Q)
    sim.reset(list(plan.q[0]) + [0.0])
    r = CamRenderer(m, a.W, a.H)
    os.makedirs("docs/media", exist_ok=True)
    out = f"docs/media/weld_{a.kind}_{a.weave}.mp4"
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), 25, (a.W, a.H))
    integ = np.zeros(6)
    bead, gif = [], []
    lead = 6
    c_wide, c_close = cam((0.20, 0.0, 0.08), 0.75, 35, -25), cam((0.27, 0.0, 0.02), 0.32, 35, -30)
    n = len(plan.q)
    for k in range(n):
        q_des = plan.q[k]
        q_ff = plan.q[min(k + lead, n - 1)]
        integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
        sim.step_cmd(q_ff + sim.gravity_offset(q_ff) + integ)
        if plan.arc[k]:
            p, ax = sim.tip()
            bead.append(p + plan.params.standoff_mm / 1000 * ax)
        if k % 2:
            continue
        ph = plan.phase[k]
        close = ph in ("approach", "preflow", "arc_start", "weld", "crater")
        img = r.render(sim.d, c_close if close else c_wide, extra_points=bead[::2],
                       point_rgba=(1.0, 0.55, 0.1, 1), point_size=0.0018)
        if plan.arc[k]:   # 아크 빛
            p, ax = sim.tip()
            img = r.render(sim.d, c_close, extra_points=bead[::2] + [p + plan.params.standoff_mm / 1000 * ax] * 1,
                           point_rgba=(1.0, 0.55, 0.1, 1), point_size=0.0018)
        img = put_text(img, f"WeldBot · {wp.title}", (20, 16), 0.7)
        img = put_text(img, f"{PHASE_KO.get(ph, ph)}   {k*DT:4.1f}s / {n*DT:4.1f}s", (20, a.H - 52), 0.8,
                       (255, 190, 120) if plan.arc[k] else (255, 255, 255))
        vw.write(img[:, :, ::-1])
        if k % 8 == 0:
            gif.append(cv2.resize(img, (a.W // 2, a.H // 2)))
    vw.release()
    r.close()
    try:
        from PIL import Image
        frames = [Image.fromarray(g) for g in gif]
        frames[0].save(out.replace(".mp4", ".gif"), save_all=True, append_images=frames[1:], duration=160, loop=0)
    except Exception as e:  # noqa: BLE001
        print("gif skipped:", e)
    print(out, f"{n*DT:.1f}s", "frames", n // 2)


if __name__ == "__main__":
    main()
