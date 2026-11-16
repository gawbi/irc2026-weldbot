import asyncio, httpx
from playwright.async_api import async_playwright
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(3000)
        c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=60)
        pid = c.post("/api/plan", json={"params": {"weave": "zigzag"}, "source": "cad"}).json()["plan_id"]
        print(c.post("/api/execute", json={"plan_id": pid, "target": "sim"}).json())
        await pg.click("button[data-view=close]")
        for t in range(8):
            await pg.wait_for_timeout(4000)
            info = await pg.evaluate("() => { const m = window.__wb.beadMesh; const v = new Float32Array(16); let p=null; if (m.count) { m.getMatrixAt(m.count-1, window.__wb.scene.matrix.clone()); } return {count: m.count, vis: m.visible} }")
            st = c.get("/api/status").json()
            print(t, info, st["exec"] and st["exec"]["phase"], st["bead_n"])
        await pg.screenshot(path="experiments/E14_ui_bead_debug.png")
        await b.close()
asyncio.run(main())
