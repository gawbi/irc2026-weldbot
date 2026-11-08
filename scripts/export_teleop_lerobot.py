"""Reviewed raw teleop episodes -> separate LeRobot train/validation datasets.

No motor commands, no deletion/overwrite. Fixed-rate resampling uses the latest
causal recorded state/action and reports the offset; it never compresses gaps.
"""
import argparse
import json
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from weldbot.observation_sync import JOINTS
from weldbot.image_preprocessing import camera_training_size, policy_image


def resample(rows,fps=20,max_gap_ms=80):
    if len(rows)<20:raise ValueError('Episode too short: at least 20 recorded frames required')
    times=np.array([(r['state_read_ns'][0]+r['state_read_ns'][1])//2 for r in rows],dtype=np.int64)
    if np.any(np.diff(times)<=0):raise ValueError('Non-monotonic/duplicate state timestamps')
    if np.max(np.diff(times))/1e6>max_gap_ms:raise ValueError('Recording gap exceeds budget; re-record this episode')
    grid=np.arange(0,(times[-1]-times[0])/1e9,1/fps)+times[0]/1e9
    indices=np.searchsorted(times/1e9,grid,side='right')-1
    lag=(grid-times[indices]/1e9)*1000
    if len(lag)==0 or lag.max()>max_gap_ms:raise ValueError('Resampling age exceeds budget')
    return indices,lag


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--raw',type=Path,default=Path('datasets/teleop_raw'))
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--repo',required=True)
    ap.add_argument('--fps',type=int,default=20)
    ap.add_argument('--no-videos',dest='videos',action='store_false',
                    help='카메라를 PNG 프레임으로 저장(기본: 동영상). 원본 해상도 PNG는 50회에 수십 GB')
    ap.add_argument('--validation-fraction',type=float,default=.2)
    args=ap.parse_args()
    if not 1<=args.fps<=30 or not 0<args.validation_fraction<.5:ap.error('fps 1..30 and validation-fraction 0..0.5 required')
    episodes=[]
    for manifest in sorted(args.raw.glob('*/manifest.json')):
        m=json.loads(manifest.read_text())
        if m.get('source')!='physical_teleoperation' or not m.get('camera_profile',{}).get('physical_mount_and_focus_confirmed'):
            continue
        if m.get('success_review') is not True or m.get('training_approved') is not True:continue
        rows=[json.loads(line) for line in (manifest.parent/'frames.jsonl').read_text().splitlines() if line]
        indices,lag=resample(rows,args.fps)
        episodes.append((manifest.parent,m,rows,indices,lag))
    if len(episodes)<5:raise SystemExit('최소 5개의 성공 검토/학습 승인된 실제 시연이 필요합니다. 미검토·실패·정적 점검 영상은 학습에 넣지 않습니다.')
    if args.output.exists():raise SystemExit('출력 경로가 이미 있습니다. 새 경로를 지정하세요.')
    signatures={json.dumps(e[1]['camera_profile'],sort_keys=True) for e in episodes}
    if len(signatures)!=1:raise SystemExit('에피소드의 카메라 프로필이 섞였습니다. 같은 설정의 데이터만 사용하세요.')
    rng=np.random.default_rng(42);rng.shuffle(episodes)
    n_val=max(1,int(round(len(episodes)*args.validation_fraction)))
    splits={'validation':episodes[:n_val],'train':episodes[n_val:]}
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    camera_profile=episodes[0][1]['camera_profile']
    features={'observation.state':{'dtype':'float32','shape':(7,),'names':JOINTS},
              'action':{'dtype':'float32','shape':(7,),'names':JOINTS}}
    for role in ('top','wrist'):
        width,height=camera_training_size(camera_profile,role)
        features['observation.images.'+role]={'dtype':'video' if args.videos else 'image','shape':(height,width,3),'names':['height','width','channels']}
    report={'source':'reviewed_physical_demonstrations','fps':args.fps,'split_by':'episode','seed':42,'splits':{}}
    for split,items in splits.items():
        ds=LeRobotDataset.create(repo_id=args.repo+'_'+split,fps=args.fps,features=features,
                                root=args.output/split,robot_type='so102',use_videos=args.videos,image_writer_threads=2)
        offsets=[]
        try:
            for path,manifest,rows,indices,lag in items:
                for index in indices:
                    row=rows[int(index)]
                    frame={'observation.state':np.asarray(row['state'],np.float32),
                           'action':np.asarray(row['action'],np.float32),'task':manifest['task']}
                    for role in ('top','wrist'):
                        bgr=cv2.imread(str(path/row['images'][role]))
                        if bgr is None:raise ValueError('Missing recorded camera image')
                        frame['observation.images.'+role]=policy_image(bgr,manifest['camera_profile'],role)
                    ds.add_frame(frame)
                ds.save_episode();offsets.extend(lag.tolist())
        finally:ds.finalize()
        report['splits'][split]={'episodes':[str(i[0]) for i in items],'frames':len(offsets),'max_resample_offset_ms':max(offsets)}
    (args.output/'export_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
