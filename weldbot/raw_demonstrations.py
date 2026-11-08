"""Lossless raw teleop episodes; timestamps remain explicit until dataset export."""
import base64
from collections import Counter
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
from .observation_sync import alignment, vector, JOINTS


class RawEpisode:
    def __init__(self, path, profile, task):
        self.path=Path(path);self.path.mkdir(parents=True,exist_ok=False)
        (self.path/'images').mkdir()
        self.file=(self.path/'frames.jsonl').open('w',buffering=1)
        self.profile=profile;self.count=0;self.rejected=Counter();self.last_state=None
        self.summary={'schema':1,'source':'physical_teleoperation','task':task,'created':time.time(),
                      'joints':JOINTS,'units':['deg']*6+['percent'],'camera_profile':profile,
                      'success_review':None,'training_approved':False}
        self._write_summary()

    def _write_summary(self):
        self.summary.update(frames=self.count,rejected=dict(self.rejected))
        tmp=self.path/'manifest.json.tmp';tmp.write_text(json.dumps(self.summary,ensure_ascii=False,indent=2));tmp.replace(self.path/'manifest.json')

    def append(self, trace, sample):
        try:
            if trace.get('mode')!='teleop' or trace.get('trace_schema')!=2:
                raise ValueError('not_physical_teleop')
            if trace.get('ramp_active') is not False:
                raise ValueError('startup_ramp')
            if trace['state_read_ns']==self.last_state:
                raise ValueError('duplicate_state')
            frames=sample['frames']
            sync=alignment(frames,trace['state_read_ns'],trace['command_ns'],
                           max_skew_ms=self.profile['camera_state_skew_budget_ms'],
                           max_age_ms=self.profile['camera_age_budget_ms'],now_ns=time.monotonic_ns())
            state=vector(trace['state_before']);action=vector(trace['sent'])
            images={}
            for role in ('top','wrist'):
                data=base64.b64decode(frames[role]['jpeg_b64'],validate=True)
                decoded=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
                expected=self.profile.get('cameras',{}).get(role,{}).get('resolution',self.profile['raw_resolution'])
                if decoded is None or [decoded.shape[1],decoded.shape[0]]!=expected:
                    raise ValueError('image_resolution_or_decode')
                tag=hashlib.sha256(str(frames[role]['stream_id']).encode()).hexdigest()[:12]
                name=f"{role}_{tag}_{int(frames[role]['frame_id']):09d}.jpg"
                target=self.path/'images'/name
                if not target.exists():target.write_bytes(data)
                images[role]='images/'+name
            metadata={r:{k:v for k,v in f.items() if k!='jpeg_b64'} for r,f in frames.items()}
            record={'index':self.count,'state':state,'action':action,'images':images,'cameras':metadata,
                    'state_read_ns':trace['state_read_ns'],'command_ns':trace['command_ns'],
                    'state_after_read_ns':trace.get('state_after_read_ns'),'session_id':trace.get('session_id'),
                    'alignment':sync}
            self.file.write(json.dumps(record)+'\n');self.count+=1;self.last_state=trace['state_read_ns']
            return True
        except (ValueError,KeyError,TypeError) as exc:
            self.rejected[str(exc)]+=1
            return False

    def close(self):
        self.file.close();self.summary['finished']=time.time();self._write_summary()
