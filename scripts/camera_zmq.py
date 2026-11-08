"""ZMQ camera view. Run both, then open http://127.0.0.1:8770 :
  python scripts/camera_zmq.py pub   # owns the USB cameras, publishes frames
  python scripts/camera_zmq.py web   # subscribes, serves the page

pub is the only reader of the USB devices. The main server and any other process
using weldbot.live_cameras subscribe to it, unless WELDBOT_CAMERA_TRANSPORT=usb.
No servo access and no motor commands.
"""
import argparse
import signal
import sys
import threading
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import uvicorn
import zmq
from weldbot import camera_zmq
from weldbot.live_cameras import Capture,configuration,camera_roles


def publish(args):
    stop=threading.Event()
    for name in (signal.SIGINT,signal.SIGTERM):
        signal.signal(name,lambda *_:stop.set())
    context=zmq.Context()
    socket=camera_zmq.publisher(context,args.endpoint)
    print(f'PUB {args.endpoint}',flush=True)
    config=configuration()
    streams={role:Capture(role,config) for role in camera_roles(config)}
    camera_zmq.publish_frames(stop,socket,streams)
    for stream in streams.values():
        stream.stopped.set();stream.thread.join(2)
    socket.close();context.term()


def serve(args):
    uvicorn.run(camera_zmq.create_app(args.endpoint),host=args.host,port=args.port,timeout_graceful_shutdown=2)


def main():
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode',choices=('pub','web'))
    ap.add_argument('--endpoint',default=camera_zmq.ENDPOINT)
    ap.add_argument('--host',default='127.0.0.1',help='web only. The stream has no login: widen with care')
    ap.add_argument('--port',type=int,default=8770,help='web only')
    args=ap.parse_args()
    (publish if args.mode=='pub' else serve)(args)


if __name__=='__main__':
    main()
