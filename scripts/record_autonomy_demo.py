"""자율 모드 시연 백업 영상: 대회 모드 UI → ▶ 자율 모드 → (스스로) 필릿 임무: 인식·계획·시뮬 미리보기·실기(Mock)·검사·보고
→ [사람] 겹치기 공작물로 교체 → 스스로 감지해 두 번째 임무 → 자율 모드 끄기.  출력: docs/media/demo_autonomy.mp4"""
import asyncio, glob, os, subprocess, sys, time
import httpx
from playwright.async_api import async_playwright

BACKEND = sys.argv[1] if len(sys.argv) > 1 else "auto"
OUT = "docs/media/demo_auto_raw"
API = "http://127.0.0.1:8765"


async def banner(pg, text, ms=4000):
    """영상 시청자용 자막(무엇이 사람 행동이고 무엇이 로봇 판단인지)."""
    await pg.evaluate("""(t) => { let b = document.getElementById('rec-banner');
      if (!b) { b = document.createElement('div'); b.id = 'rec-banner';
        b.style.cssText = 'position:fixed;left:50%;top:70px;transform:translateX(-50%);z-index:9999;background:rgba(20,20,20,.85);color:#fff;font:600 22px sans-serif;padding:10px 22px;border-radius:10px';
        document.body.appendChild(b); }
      b.textContent = t; b.style.display = 'block'; }""", text)
    await pg.wait_for_timeout(ms)
    await pg.evaluate("() => { const b = document.getElementById('rec-banner'); if (b) b.style.display = 'none'; }")


async def wait_missions(c, n, t=400):
    t0 = time.time()
    while time.time() - t0 < t:
        st = c.get("/api/auto/status").json()
        if st["missions"] >= n and st["state"] == "watching":
            return st["last"]
        await asyncio.sleep(1)


async def main():
    c = httpx.Client(base_url=API, timeout=120)
    c.post("/api/auto/stop"); c.post("/api/stop"); c.post("/api/real/disconnect")
    c.post("/api/workpiece", json={"kind": "fillet"})
    c.post("/api/real/connect", json={"bus": "mock"}); c.post("/api/real/reset_estop")
    c.post("/api/home", params={"target": "real"}); await asyncio.sleep(4)
    os.makedirs(OUT, exist_ok=True)
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        ctx = await b.new_context(viewport={"width": 1600, "height": 900}, record_video_dir=OUT,
                                  record_video_size={"width": 1600, "height": 900})
        pg = await ctx.new_page()
        await pg.goto(API + "/"); await pg.wait_for_timeout(2500)
        await pg.check("#contest-mode"); await pg.select_option("#backend", BACKEND)
        await pg.click("button[data-view=iso]")
        await pg.wait_for_timeout(4000)        # 녹화 초기 몇 초는 화면 배율이 깨져 잘라낸다(-ss)
        await banner(pg, "시작 신호 1회: ▶ 자율 모드 — 이후 사람은 공작물만 놓는다", 3500)
        n0 = c.get("/api/auto/status").json()["missions"]      # 임무 수는 서버 수명 동안 누적
        await pg.click("#btn-auto")
        await banner(pg, "로봇이 스스로: 인식 → 조건 결정 → 계획·시뮬 검증 → 시뮬 미리보기 → 실물 → 검사", 5000)
        m1 = await wait_missions(c, n0 + 1)
        await pg.wait_for_timeout(5000)
        c.post("/api/workpiece", json={"kind": "lap", "x0": 0.27, "y0": 0.0})
        await banner(pg, "[사람] 겹치기 공작물로 교체 — 로봇이 새 공작물을 스스로 감지", 4000)
        m2 = await wait_missions(c, n0 + 2)
        await pg.wait_for_timeout(6000)
        await pg.click("#btn-auto"); await pg.wait_for_timeout(2500)
        await ctx.close(); await b.close()
    c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
    vids = sorted(glob.glob(OUT + "/*.webm"), key=os.path.getmtime)
    out = "docs/media/demo_autonomy.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", "6.5", "-i", vids[-1], "-c:v", "libx264", "-pix_fmt", "yuv420p",
                    "-crf", "28", "-preset", "veryfast", out], check=True)
    print("missions", [(m or {}).get("wall_s") for m in (m1, m2)], "video", out)

asyncio.run(main())
