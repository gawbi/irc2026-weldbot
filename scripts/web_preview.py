"""웹 화면 미리보기 (서버 코드 안 건드림, 11-12).

    .venv/bin/python scripts/web_preview.py web/lerobot_gui_v2.html            # http://127.0.0.1:8781
    .venv/bin/python scripts/web_preview.py web/lerobot_gui_v2.html --port 8782 --upstream http://127.0.0.1:8780

/ 는 주어진 HTML 파일(요청마다 새로 읽음), 나머지 경로(/api/..., /reference/...)는 upstream(기존 GUI 서버)으로 그대로
넘긴다. 그래서 새 화면이 진짜 서버·진짜 버튼으로 동작한다 — 로봇 실행 버튼도 진짜이므로 주의.
카메라는 페이지가 직접 :8770 웹소켓(camera_zmq.py web)에서, YOLO 는 :8792 에서 받으므로 이 프록시를 거치지 않는다.
"""
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("page", type=Path)
    ap.add_argument("--port", type=int, default=8781)
    ap.add_argument("--upstream", default="http://127.0.0.1:8780")
    a = ap.parse_args()
    import httpx
    import uvicorn
    from fastapi import FastAPI, Request, Response
    from fastapi.responses import FileResponse

    page = (a.page if a.page.is_absolute() else ROOT / a.page).resolve()
    app = FastAPI()
    client = httpx.AsyncClient(base_url=a.upstream, timeout=30)

    @app.get("/")
    def index():
        return FileResponse(page, headers={"Cache-Control": "no-store"})

    @app.api_route("/{path:path}", methods=["GET", "POST"])
    async def proxy(path: str, request: Request):
        try:
            r = await client.request(request.method, "/" + path, params=request.query_params,
                                     content=await request.body(),
                                     headers={"content-type": request.headers.get("content-type", "application/json")})
        except httpx.HTTPError as exc:
            return Response(f'{{"detail": "GUI 서버({a.upstream}) 연결 실패: {exc!r}"}}', 502,
                            media_type="application/json")
        return Response(r.content, r.status_code, media_type=r.headers.get("content-type"))

    print(f"미리보기: http://127.0.0.1:{a.port}  ({page}, API → {a.upstream})", flush=True)
    uvicorn.run(app, host="127.0.0.1", port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
