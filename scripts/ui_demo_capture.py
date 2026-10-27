"""UI 시나리오 캡처: 에이전트에 자연어 지시 → 응답 → 시뮬 용접 진행 중 스크린샷 여러 장."""
import asyncio, sys
from playwright.async_api import async_playwright

MSG = sys.argv[1] if len(sys.argv) > 1 else "T자 필릿을 지그재그 위빙으로 용접해줘. 시뮬로 먼저 보여줘."
BACKEND = sys.argv[2] if len(sys.argv) > 2 else "builtin"
PREFIX = sys.argv[3] if len(sys.argv) > 3 else "docs/figures/ui"

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        errs = []
        pg.on("pageerror", lambda e: errs.append(str(e)))
        await pg.goto("http://127.0.0.1:8765/")
        await pg.wait_for_timeout(3000)
        await pg.select_option("#backend", BACKEND)
        await pg.fill("#chat-in", MSG)
        await pg.click("#chat-form button[type=submit]")
        # 에이전트 응답 대기(최대 300 s)
        for _ in range(300):
            await pg.wait_for_timeout(1000)
            if await pg.locator(".msg.bot").count() > 0:
                break
        await pg.click("button[data-view=close]")
        for i, wait in enumerate([6000, 8000, 10000]):
            await pg.wait_for_timeout(wait)
            await pg.screenshot(path=f"{PREFIX}_weld_{i}.png")
        await pg.click("button[data-tab=plan]")
        await pg.click("button[data-view=iso]")
        await pg.wait_for_timeout(1500)
        await pg.screenshot(path=f"{PREFIX}_report.png")
        await pg.click("button[data-tab=cam]")
        await pg.click("button[data-cam=scan]")
        await pg.wait_for_timeout(2500)
        await pg.screenshot(path=f"{PREFIX}_camera.png")
        print("errors:", errs or "none")
        await b.close()

asyncio.run(main())
