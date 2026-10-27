"""웹 UI 스모크 테스트: 페이지 로드 → 3D 렌더 → (옵션) 계획 버튼 → 스크린샷. 콘솔 에러 수집."""
import asyncio, sys
from playwright.async_api import async_playwright

URL = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8765/"
OUT = sys.argv[2] if len(sys.argv) > 2 else "experiments/ui.png"
ACTION = sys.argv[3] if len(sys.argv) > 3 else ""

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        errs = []
        pg.on("console", lambda m: errs.append(f"{m.type}: {m.text}") if m.type in ("error", "warning") else None)
        pg.on("pageerror", lambda e: errs.append(f"pageerror: {e}"))
        await pg.goto(URL)
        await pg.wait_for_timeout(4000)
        if ACTION == "plan":
            await pg.click("button[data-tab=plan]")
            await pg.click("#btn-plan")
            await pg.wait_for_timeout(12000)
            await pg.click("button[data-view=close]")
            await pg.wait_for_timeout(3000)
        elif ACTION == "exec":
            await pg.click("button[data-tab=plan]")
            await pg.click("#btn-plan")
            await pg.wait_for_timeout(12000)
            await pg.click("#btn-exec-sim")
            await pg.click("button[data-view=close]")
            await pg.wait_for_timeout(22000)
        await pg.screenshot(path=OUT)
        print("\n".join(errs) or "no console errors")
        await b.close()

asyncio.run(main())
