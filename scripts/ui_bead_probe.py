import asyncio, httpx
from playwright.async_api import async_playwright
JS = """() => { const W = window.__wb, m = W.beadMesh, out = [];
  const M = new (W.scene.matrix.constructor)(); const v = W.scene.position.clone();
  const col = m.instanceColor ? Array.from(m.instanceColor.array.slice(0, 6)) : null;
  for (const i of [0, Math.floor(m.count/2), m.count-1]) { if (i < 0) continue; m.getMatrixAt(i, M); v.setFromMatrixPosition(M);
    const w = v.clone(); v.project(W.camera); out.push({i, world: [w.x, w.y, w.z].map(x=>+x.toFixed(4)), ndc: [v.x, v.y, v.z].map(x=>+x.toFixed(3))}); }
  return {count: m.count, col, out, frustumCulled: m.frustumCulled, bs: m.boundingSphere}; }"""
async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        pg = await b.new_page(viewport={"width": 1600, "height": 900})
        await pg.goto("http://127.0.0.1:8765/"); await pg.wait_for_timeout(3000)
        c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=60)
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        c.post("/api/execute", json={"plan_id": pid, "target": "sim"})
        await pg.click("button[data-view=close]")
        await pg.wait_for_timeout(16000)
        print(await pg.evaluate(JS))
        await pg.screenshot(path="experiments/E14_ui_bead_probe.png")
        await b.close()
asyncio.run(main())
