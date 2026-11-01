"""Flask HTTP/WebSocket frontend for the existing single robot backend.

No simulator/servo imports here: Gunicorn must not create extra robot owners.
"""
import atexit
import os
from urllib.parse import urlsplit, urlunsplit

from flask import Flask, Response, jsonify, request, stream_with_context, send_file
from flask_sock import Sock
import httpx
from simple_websocket import ConnectionClosed as ClientClosed
from websockets.exceptions import ConnectionClosed as UpstreamClosed
from websockets.sync.client import connect

HOP_HEADERS = {'connection','keep-alive','proxy-authenticate','proxy-authorization',
               'te','trailer','transfer-encoding','upgrade','proxy-connection'}


def forwarded_headers(headers, exclude=()):
    blocked = HOP_HEADERS | set(exclude)
    blocked |= {part.strip().lower() for part in headers.get('connection','').split(',')}
    return [(key,value) for key,value in headers.items() if key.lower() not in blocked]


def create_app(upstream=None, transport=None):
    app = Flask(__name__, static_folder=None)
    app.config['DEBUG'] = False
    base = (upstream or os.environ.get('WELDBOT_BACKEND_URL','http://127.0.0.1:8765')).rstrip('/')
    client = httpx.Client(transport=transport,trust_env=False,follow_redirects=False,
                         timeout=httpx.Timeout(180,connect=3,pool=3),
                         limits=httpx.Limits(max_connections=32,max_keepalive_connections=16))
    app.extensions['weldbot_upstream'] = client
    atexit.register(client.close)
    sock = Sock(app)

    @app.get('/flask-health')
    def health():
        try:
            response = client.get(base+'/api/isaac/status')
            return jsonify(framework='Flask',backend_reachable=response.status_code==200,
                           isaac_running=response.json().get('running',False))
        except (httpx.HTTPError,ValueError):
            return jsonify(framework='Flask',backend_reachable=False,isaac_running=False),503

    @app.get('/setup')
    def training_setup_page():
        from pathlib import Path
        return send_file(Path(__file__).resolve().parents[1]/'web/training_setup.html')

    @app.get('/api/setup/status')
    def training_setup_status():
        from .training_setup import status
        return jsonify(status())

    @app.post('/api/setup/confirm-cameras')
    def confirm_training_cameras():
        from .training_setup import confirm_cameras
        body=request.get_json(silent=True) or {}
        try:
            camera_status=client.get(base+'/api/cameras/live/status');camera_status.raise_for_status()
            images={}
            for role in ('top','wrist'):
                result=client.get(base+'/api/cameras/live/'+role+'.jpg');result.raise_for_status();images[role]=result.content
            profile=confirm_cameras(camera_status.json(),images,body.get('mount_fixed') is True,body.get('focus_checked') is True)
            return jsonify(ok=True,profile=profile)
        except (ValueError,httpx.HTTPError) as exc:
            return jsonify(detail=str(exc)),409

    @sock.route('/ws')
    def websocket(ws):
        parsed=urlsplit(base)
        uri=urlunsplit(('wss' if parsed.scheme=='https' else 'ws',parsed.netloc,parsed.path+'/ws','',''))
        try:
            # Backend /ws is a server-to-client state stream; controls use REST.
            with connect(uri,proxy=None,open_timeout=3,close_timeout=2,max_queue=1,max_size=16*1024*1024) as upstream_ws:
                for message in upstream_ws:
                    ws.send(message)
        except (ClientClosed,UpstreamClosed,OSError,TimeoutError):
            pass
        finally:
            ws.close()

    @app.route('/',defaults={'path':''},methods=['GET','HEAD','POST','PUT','PATCH','DELETE','OPTIONS'])
    @app.route('/<path:path>',methods=['GET','HEAD','POST','PUT','PATCH','DELETE','OPTIONS'])
    def proxy(path):
        url=base+'/'+path
        if request.query_string:
            url+='?'+request.query_string.decode('latin1')
        headers=forwarded_headers(request.headers,exclude=('host','content-length'))
        try:
            outgoing=client.build_request(request.method,url,headers=headers,content=request.get_data(cache=False))
            upstream_response=client.send(outgoing,stream=True)
        except httpx.HTTPError:
            return jsonify(detail='로봇 백엔드 연결 실패. scripts/run_server.sh 실행 상태를 확인하세요.'),502
        def chunks():
            try:
                yield from upstream_response.iter_raw()
            finally:
                upstream_response.close()
        # Preserve camera timestamps and SSE chunks; add no image/history queue.
        response=Response(stream_with_context(chunks()),status=upstream_response.status_code,
                          headers=forwarded_headers(upstream_response.headers))
        response.call_on_close(upstream_response.close)
        return response

    return app
