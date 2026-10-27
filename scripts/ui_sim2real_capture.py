"""E19d: UI 에서 '실제 로봇으로 용접' 지시 → 시뮬 미리보기 → 실기(Mock) 실행 전 과정 캡처 + 상태 전이 기록."""
import asyncio, json, time
import httpx
from playwright.async_api import async_playwright

async def main():
    c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=120)
    c.post("/api/stop"); c.post("/api/workpiece", json={"kind": "fillet"})
    print(c.post("/api/real/connect", json={"bus": "mock"}).json())
    c.post("/api/real/reset_estop")
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(3000)
        await pg.select_option("#backend", "builtin")
        await pg.fill("#chat-in", "T자 필릿을 삼각 위빙으로 실제 로봇으로 용접해줘.")
        t0 = time.time()
        await pg.click("#chat-form button[type=submit]")
        trans, shots = [], {}
        last = None
        while time.time() - t0 < 360:
            st = c.get("/api/status").json(); ex = st["exec"]
            key = None if ex is None else (ex["target"], ex.get("then"))
            if key != last:
                trans.append({"t": round(time.time() - t0, 1), "exec": key, "phase": ex and ex["phase"]})
                last = key
            if ex and ex["target"] == "sim" and ex["phase"] == "weld" and "preview" not in shots:
                await pg.click("button[data-view=close]"); await pg.wait_for_timeout(800)
                await pg.screenshot(path="docs/figures/ui_sim2real_preview.png"); shots["preview"] = 1
            if ex and ex["target"] == "real" and ex["phase"] == "weld" and "real" not in shots:
                await pg.wait_for_timeout(5000)
                await pg.screenshot(path="docs/figures/ui_sim2real_real.png"); shots["real"] = 1
            if ex is None and "real" in shots:
                break
            await asyncio.sleep(0.5)
        await pg.wait_for_timeout(1500)
        await pg.screenshot(path="docs/figures/ui_sim2real_done.png")
        chat = await pg.locator("#chat").inner_text()
        await b.close()
    c.post("/api/real/disconnect")
    out = {"transitions": trans, "shots": list(shots), "chat_tail": chat[-1200:]}
    json.dump(out, open("experiments/E19d_ui_sim2real.json", "w"), ensure_ascii=False, indent=1)
    print(json.dumps(out, ensure_ascii=False, indent=1))

asyncio.run(main())
