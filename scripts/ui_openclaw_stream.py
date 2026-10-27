"""E43: 웹 UI → OpenClaw 백엔드(스트리밍) 리허설. 진행 이벤트가 채팅에 실시간으로 표시되는지 확인."""
import asyncio, time
from playwright.async_api import async_playwright
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        errs = []; pg.on("pageerror", lambda e: errs.append(str(e)))
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(2500)
        await pg.select_option("#backend", "openclaw")
        await pg.fill("#chat-in", "T자 필릿을 표준 조건으로 용접해서 시뮬로 보여주고, 끝나면 검사 결과도 알려줘.")
        t0 = time.time(); await pg.click("#chat-form button[type=submit]")
        seen = 0
        for _ in range(400):
            await pg.wait_for_timeout(1000)
            n = await pg.locator("#chat .step, #chat .msg.sys").count()
            if n != seen:
                print(f"{time.time()-t0:5.1f}s chat items {n}"); seen = n
            if await pg.locator("#chat .msg.bot").count():
                break
        await pg.wait_for_timeout(1500)
        await pg.screenshot(path="docs/figures/ui_openclaw_stream.png")
        print((await pg.locator("#chat").inner_text())[-1500:])
        print("errors:", errs or "none", "total", round(time.time()-t0, 1))
        await b.close()
asyncio.run(main())
