"""E55 UI 확인: 자율 모드 버튼 → 감시·임무 진행 화면 캡처 → ■ 로 해제되는지."""
import asyncio, httpx
from playwright.async_api import async_playwright


async def main():
    c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=60)
    c.post("/api/auto/stop"); c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(3000)
        await pg.select_option("#backend", "builtin")
        await pg.click("#btn-auto")
        for t in range(60):
            await pg.wait_for_timeout(2000)
            st = c.get("/api/status").json()
            if st["exec"] is not None and t > 3:
                break
        await pg.wait_for_timeout(6000)
        print("label(running):", await pg.inner_text("#btn-auto"), "| auto:", c.get("/api/auto/status").json()["state"])
        await pg.screenshot(path="experiments/E55_ui_autonomy.png")
        await pg.click("#btn-stop")
        for _ in range(30):
            await pg.wait_for_timeout(1000)
            if c.get("/api/auto/status").json()["state"] == "idle":
                break
        await pg.wait_for_timeout(1500)
        print("label(after stop):", await pg.inner_text("#btn-auto"), "| auto:", c.get("/api/auto/status").json()["state"])
        await b.close()

asyncio.run(main())
