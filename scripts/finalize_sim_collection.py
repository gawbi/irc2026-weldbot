"""Wait for a full simulation batch, audit it and export train/validation data.

This background worker never commands hardware or starts model training. It
stops if collection fails/is paused/replaced, and refuses partial XYZ batches.
"""
import argparse,json,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--raw',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--repo',required=True);ap.add_argument('--episodes',type=int,default=50)
    a=ap.parse_args();a.raw=a.raw.resolve();a.output=a.output.resolve()
    status_path=ROOT/'outputs/sim_collection/status.json'
    def status():return json.loads(status_path.read_text())
    def publish(**fields):
        s=status()
        if s.get('dataset')!=str(a.raw):raise RuntimeError('A different collection job owns the monitor')
        s.update(fields,time=time.time());tmp=status_path.with_suffix('.json.tmp');tmp.write_text(json.dumps(s,ensure_ascii=False));tmp.replace(status_path)
    deadline=time.monotonic()+4*3600
    while time.monotonic()<deadline:
        s=status()
        if s.get('dataset')!=str(a.raw):raise SystemExit('Collection replaced; stopping this finalizer')
        if s['phase'] in ('failed','paused'):raise SystemExit('Collection stopped: '+s.get('detail',''))
        if (a.raw/'collection_report.json').is_file():break
        time.sleep(5)
    else:raise SystemExit('Collection did not finish within four hours')
    env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    def run_stage(command):
        child=subprocess.Popen(command,cwd=ROOT,env=env)
        while child.poll() is None:
            publish()
            time.sleep(5)
        if child.returncode:raise subprocess.CalledProcessError(child.returncode,command)
    try:
        publish(phase='validating',detail=f'{a.episodes}회 전체 XYZ 저장 완료. 모든 프레임의 충돌·추종·끝점 도달·영상/명령 정렬을 검증 중입니다.')
        run_stage([sys.executable,'scripts/validate_sim_demonstrations.py','--raw',str(a.raw),
            '--expected-episodes',str(a.episodes),'--approve-for-sim-training'])
        publish(phase='exporting',detail='전체 XYZ 품질 검사 통과. ACT/SmolVLA 공통 학습·검증 데이터로 변환 중입니다.')
        run_stage([sys.executable,'scripts/export_sim_lerobot.py','--raw',str(a.raw),
            '--output',str(a.output),'--repo',a.repo])
        publish(phase='ready',training_dataset=str(a.output),detail=f'{a.episodes}회 전체 XYZ 시뮬 시연 검증·학습 데이터 변환 완료. 실물 작업 성공 및 실제 용접 품질 검증은 포함하지 않습니다.')
    except BaseException as exc:
        publish(phase='failed',detail='수집 후 검증/변환 오류: '+str(exc));raise


if __name__=='__main__':main()
