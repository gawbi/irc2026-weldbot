"""시연 백업 영상 녹화: 대회 모드 UI + OpenClaw(auto) 자연어 지시 → 미리보기 → 실기(Mock) → 검사."""
import asyncio, glob, os, sys, time
import httpx
from playwright.async_api import async_playwright

BACKEND = sys.argv[1] if len(sys.argv) > 1 else "auto"
OUT = "docs/media/demo_ui_raw"
MSGS = ["T자 필릿을 지그재그 위빙으로 실제 로봇으로 용접해줘.", "방금 용접 검사해줘."]


async def wait_idle(c, t=300):
    t0 = time.time()
    while time.time() - t0 < t:
        if c.get("/api/status").json()["exec"] is None:
            return
        await asyncio.sleep(1)


async def main():
    c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=120)
    c.post("/api/stop"); c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
    c.post("/api/real/connect", json={"bus": "mock"}); c.post("/api/real/reset_estop")
    c.post("/api/home", params={"target": "real"}); await wait_idle(c)
    c.post("/api/home", params={"target": "sim"}); await wait_idle(c)
    os.makedirs(OUT, exist_ok=True)
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        ctx = await b.new_context(viewport={"width": 1600, "height": 900}, record_video_dir=OUT,
                                  record_video_size={"width": 1600, "height": 900})
        pg = await ctx.new_page()
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(2500)
        await pg.check("#contest-mode"); await pg.select_option("#backend", BACKEND)
        await pg.click("button[data-view=iso]")
        for i, m in enumerate(MSGS):
            await pg.fill("#chat-in", m); await pg.wait_for_timeout(800)
            n0 = await pg.locator("#chat .msg.bot").count()
            await pg.click("#chat-form button[type=submit]")
            for _ in range(300):
                await pg.wait_for_timeout(1000)
                if await pg.locator("#chat .msg.bot").count() > n0:
                    break
            if i == 0:   # 실행(미리보기 → 실기) 동안 근접 시점
                await pg.click("button[data-view=close]")
                await wait_idle(c)
                await pg.click("button[data-view=iso]")
            await pg.wait_for_timeout(3000)
        await ctx.close(); await b.close()
    c.post("/api/real/disconnect")
    vids = sorted(glob.glob(OUT + "/*.webm"), key=os.path.getmtime)
    print("video", vids[-1] if vids else None)

asyncio.run(main())
