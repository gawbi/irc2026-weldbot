"""Export audited full-XYZ Isaac demonstrations to the same LeRobot policy schema.

Keeps simulation provenance and episode splits separate from physical data.
No motor interfaces, network upload or overwriting of an existing dataset.
"""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import cv2
import numpy as np
from weldbot.sim_data import JOINTS


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--raw',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--repo',required=True);a=ap.parse_args()
    if a.output.exists():ap.error('Output already exists')
    if (a.raw/'superseded.json').exists():ap.error('Superseded partial batch is excluded')
    quality=json.loads((a.raw/'quality_report.json').read_text())
    if quality['passed']!=quality['expected_episodes'] or quality['failed']:ap.error('Full batch quality audit must pass first')
    episodes=[]
    for path in sorted(a.raw.glob('episode_*')):
        m=json.loads((path/'manifest.json').read_text())
        if not m.get('training_approved') or not m.get('simulation_quality_check',{}).get('full_xyz_completed'):
            ap.error('Only approved complete XYZ episodes may be exported')
        episodes.append((path,m))
    if len(episodes)<5:ap.error('At least five complete episodes required for an episode split')
    if len({m['task'] for _,m in episodes})!=1:ap.error('Mixed task instructions')
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    features={k:{'dtype':'float32','shape':(7,),'names':JOINTS} for k in ('observation.state','action')}
    for role in ('top','wrist'):
        features['observation.images.'+role]={'dtype':'image','shape':(240,320,3),'names':['height','width','channels']}
    rng=np.random.default_rng(42);rng.shuffle(episodes);n_val=max(1,round(len(episodes)*.2))
    groups={'validation':episodes[:n_val],'train':episodes[n_val:]};report={'source':'audited_full_xyz_isaac_simulation','fps':20,'split_by':'episode','seed':42,'splits':{},
        'fixed_fixture':True,'physical_geometry_match_confirmed':False,'unseen_placement_generalization_validated':False}
    for split,items in groups.items():
        ds=LeRobotDataset.create(repo_id=a.repo+'_'+split,fps=20,features=features,root=a.output/split,
            robot_type='so102',use_videos=False,image_writer_threads=2)
        count=0
        try:
            for path,m in items:
                for line in (path/'frames.jsonl').read_text().splitlines():
                    row=json.loads(line);frame={'observation.state':np.array(row['state'],np.float32),
                        'action':np.array(row['action'],np.float32),'task':m['task']}
                    for role in ('top','wrist'):
                        bgr=cv2.imread(str(path/row['images'][role]))
                        if bgr is None:raise ValueError('Missing Isaac image')
                        frame['observation.images.'+role]=cv2.cvtColor(cv2.resize(bgr,(320,240),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2RGB)
                    ds.add_frame(frame);count+=1
                ds.save_episode()
        finally:ds.finalize()
        report['splits'][split]={'episodes':[p.name for p,_ in items],'frames':count}
    (a.output/'export_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
