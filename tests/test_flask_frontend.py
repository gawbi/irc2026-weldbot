"""Flask frontend preserves camera age metadata, requests, streaming, and failures."""
import httpx
from weldbot.flask_frontend import create_app


def response(status, body, headers=None):
    return httpx.Response(status,stream=httpx.ByteStream(body),headers=headers)


def test_camera_bytes_and_age_headers_are_preserved():
    def upstream(req):
        assert str(req.url)=='http://backend/api/cameras/live/wrist.jpg?t=10'
        return response(200,b'\xff\xd8jpeg',{'Content-Type':'image/jpeg','X-Frame-Id':'12','X-Frame-Age-Ms':'38','Cache-Control':'no-store'})
    app=create_app('http://backend',httpx.MockTransport(upstream))
    with app.test_client() as c:
        r=c.get('/api/cameras/live/wrist.jpg?t=10')
        assert r.data==b'\xff\xd8jpeg' and r.headers['X-Frame-Id']=='12'
        assert r.headers['X-Frame-Age-Ms']=='38'
        assert r.headers['Cache-Control']=='no-store'


def test_post_body_and_error_status_are_not_reinterpreted():
    def upstream(req):
        assert req.method=='POST' and req.content==b'{"roles":["wrist"]}'
        assert req.headers['X-WeldBot-Agent']=='1'
        return response(409,b'{"detail":"stale input"}',{'Content-Type':'application/json'})
    app=create_app('http://backend',httpx.MockTransport(upstream))
    with app.test_client() as c:
        r=c.post('/api/cameras/model/sample',data=b'{"roles":["wrist"]}',headers={'Content-Type':'application/json','X-WeldBot-Agent':'1'})
        assert r.status_code==409 and r.json['detail']=='stale input'


def test_backend_outage_returns_502():
    def upstream(req):
        raise httpx.ConnectError('offline',request=req)
    app=create_app('http://backend',httpx.MockTransport(upstream))
    with app.test_client() as c:
        assert c.get('/isaac').status_code==502
        assert c.get('/flask-health').status_code==503


def test_sse_remains_a_stream():
    class Events(httpx.SyncByteStream):
        def __iter__(self):
            yield b'data: one\n\n'
            yield b'data: two\n\n'
    def upstream(req):
        return httpx.Response(200,stream=Events(),headers={'Content-Type':'text/event-stream'})
    app=create_app('http://backend',httpx.MockTransport(upstream))
    with app.test_client() as c:
        r=c.get('/api/events',buffered=False)
        assert next(r.response)==b'data: one\n\n'
        assert next(r.response)==b'data: two\n\n'
        r.close()
