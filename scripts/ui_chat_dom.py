import asyncio
from playwright.async_api import async_playwright
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        logs = []
        pg.on("console", lambda m: logs.append(m.text))
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(2500)
        await pg.select_option("#backend", "builtin")
        await pg.fill("#chat-in", "현재 상태만 알려줘")
        await pg.click("#chat-form button[type=submit]")
        for i in range(90):
            await pg.wait_for_timeout(1000)
            n_step = await pg.locator("#chat .step").count(); n_bot = await pg.locator("#chat .msg.bot").count()
            if i % 5 == 0 or n_bot:
                print(i, "steps", n_step, "bot", n_bot)
            if n_bot:
                break
        print((await pg.locator("#chat").inner_text())[-600:])
        await pg.click("button[data-tab=agent]")
        await pg.screenshot(path="experiments/E41_ui_chat_stream.png")
        print("console:", logs[-5:])
        await b.close()
asyncio.run(main())
