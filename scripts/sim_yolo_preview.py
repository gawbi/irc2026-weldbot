"""Shared CPU YOLO viewer for Isaac and real USB cameras; never commands robots."""
import base64
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'outputs/yolo_runtime'))
sys.path.insert(0,str(ROOT))
os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'outputs/yolo_config'))
os.environ.setdefault('CUDA_VISIBLE_DEVICES','')
from weldbot.sim_yolo import current_packet


def atomic(path,data):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data));tmp.replace(path)


def main():
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    from weldbot.yolo_overlay import infer_overlay
    from weldbot.camera_zmq import ZmqCapture
    from weldbot.live_cameras import configuration,FrameUnavailable
    from weldbot.real_yolo import fresh_result
    cfg=json.loads((ROOT/'config/sim_yolo.json').read_text())
    real_cfg=json.loads((ROOT/'config/real_yolo.json').read_text())
    torch.set_num_threads(cfg['threads']);torch.set_num_interop_threads(1);cv2.setNumThreads(1)
    monitor=ROOT/'outputs/sim_collection';monitor.mkdir(exist_ok=True,parents=True)
    output=monitor/'yolo_packet.json'
    real_output=ROOT/'outputs/real_yolo';real_output.mkdir(exist_ok=True,parents=True)
    atomic(output,{'ready':False,'reason':'loading_models'})
    for role in ('top','wrist'):atomic(real_output/(role+'.json'),{'ready':False,'reason':'loading_models'})
    models={role:YOLO(str(ROOT/path)) for role,path in cfg['models'].items()}
    # First predictor setup resets CPU thread limits; restore them after warm-up.
    for model in models.values():
        model.predict(np.zeros((360,480,3),np.uint8),device='cpu',imgsz=cfg['imgsz'],verbose=False)
        torch.set_num_threads(cfg['threads'])
    provenance={role:{'path':path,'sha256':hashlib.sha256((ROOT/path).read_bytes()).hexdigest(),
                       'task':models[role].task,'classes':models[role].names} for role,path in cfg['models'].items()}
    streams={role:ZmqCapture(role,configuration()) for role in ('top','wrist')}
    previous={};due={};errors={}
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(0))

    def simulated():
        packet=json.loads((monitor/'camera_packet.json').read_text())
        state=json.loads((monitor/'status.json').read_text())
        identity=(packet.get('dataset'),packet.get('frame_id'))
        if not current_packet(packet,state,cfg['max_age_s']):
            atomic(output,{'ready':False,'reason':'stale_source'});return
        if identity==previous.get('sim'):return
        result={'ready':True,'dataset':packet['dataset'],'frame_id':packet['frame_id'],
            'capture_time':packet['capture_time'],'images':{},'detections':{},
            'inference_ms':{},'device':'cpu','cpu_threads':torch.get_num_threads(),
            'models':provenance,'label_scope':cfg['label_scope']}
        for role in ('top','wrist'):
            annotated=infer_overlay(models[role],base64.b64decode(packet['images'][role]),cfg)
            result['images'][role]=annotated['jpeg_b64']
            result['detections'][role]=annotated['detections'];result['inference_ms'][role]=annotated['inference_ms']
        result['completed_time']=time.time()
        atomic(output,result if current_packet(result,state,cfg['max_age_s']) else {'ready':False,'reason':'inference_too_old'})
        previous['sim']=identity

    def real(role):
        path=real_output/(role+'.json')
        try:packet=streams[role].latest(real_cfg['max_input_age_ms'],verified=True)
        except FrameUnavailable:
            atomic(path,{'ready':False,'reason':'source_unavailable'});return
        identity=(packet.stream_id,packet.frame_id)
        if identity==previous.get(role):return
        annotated=infer_overlay(models[role],packet.jpeg,real_cfg)
        result={**packet.metadata(),**annotated,'ready':True,'device':'cpu',
            'model':provenance[role],'cpu_threads':torch.get_num_threads(),
            'completed_mono_ns':time.monotonic_ns(),'role':role,'purpose':'visualization_only'}
        if not fresh_result(result,packet.stream_id,max_age_ms=real_cfg['max_result_age_ms']):
            result={'ready':False,'reason':'inference_too_old'}
        atomic(path,result);previous[role]=identity

    try:
        while True:
            # Three independent latest slots. Slow/unplugged sources cannot block
            # the other cameras, and all jobs share exactly one copy of each model.
            for job,rate in (('top',real_cfg['max_fps']),('wrist',real_cfg['max_fps']),('sim',cfg['max_fps'])):
                now=time.monotonic()
                if now<due.get(job,0):continue
                due[job]=now+1/rate
                try:
                    simulated() if job=='sim' else real(job)
                    errors.pop(job,None)
                except Exception as exc:
                    path=output if job=='sim' else real_output/(job+'.json')
                    atomic(path,{'ready':False,'reason':'inference_error'})
                    error=f'{type(exc).__name__}: {exc}'
                    if errors.get(job)!=error:print(job,error,flush=True);errors[job]=error
            time.sleep(.01)
    finally:
        atomic(output,{'ready':False,'reason':'stopped'})
        for role,stream in streams.items():
            stream.stopped.set();stream.thread.join(timeout=2)
            atomic(real_output/(role+'.json'),{'ready':False,'reason':'stopped'})


if __name__=='__main__':main()
