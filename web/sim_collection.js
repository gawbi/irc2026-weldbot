// This panel reads only Isaac-generated preview files, never the real USB feeds.
const simPhaseNames={planning:'경로 검증 중',starting:'RTX 카메라 준비 중',capturing:'수집 중',complete:'저장 완료',validating:'품질 검증 중',exporting:'학습 데이터 변환 중',ready:'학습 데이터 준비 완료',failed:'수집 중단',paused:'대기',not_started:'시작 전'};
const simPreviewUrls={};let simPreviewId=null,simDataset=null;
for(const button of document.querySelectorAll('[data-sim-fullscreen]'))button.onclick=async()=>{
 try{if(document.fullscreenElement)await document.exitFullscreen();else await button.closest('.camera-card').requestFullscreen();}
 catch(e){button.textContent='전체 화면 사용 불가';}
};
async function updateSimCollection(){
 try{
  const response=await fetch('/api/sim-collection/status',{cache:'no-store'});
  if(!response.ok)throw Error('수집 상태 연결 오류');
  const s=await response.json();
  if(s.dataset!==simDataset){simDataset=s.dataset;simPreviewId=null;for(const role of ['top','wrist','side']){document.querySelector('#sim-'+role).hidden=true;document.querySelector('#sim-'+role+'-wait').hidden=false;}}
  document.querySelector('#collection-phase').textContent=(simPhaseNames[s.phase]||s.phase)+(s.responding||['complete','ready','failed','not_started','paused'].includes(s.phase)?'':' · 작업 응답 대기');
  document.querySelector('#collection-progress').textContent=`저장 완료 ${s.completed_episodes||0} / ${s.requested_episodes||0} 에피소드 · 영상/상태/명령 ${s.saved_frames||0} 프레임 · 검증된 경로 ${s.prepared_plans||0}개`;
  const bar=document.querySelector('#collection-bar');bar.max=s.requested_episodes||50;bar.value=s.completed_episodes||0;
  const seam=({0:'X',1:'Y',2:'Z'})[s.current_seam_index];
  const motion=s.current_motion_phase==='weld'?`${seam||''} 전체 구간 추종`:({move:'연결 이동',approach:'접근',retract:'후퇴',home:'종료 자세로 이동',preflow:'정착',arc_start:'시작 자세',crater:'끝점 정착'})[s.current_motion_phase];
  document.querySelector('#collection-note').textContent=(s.detail||'영상·관절값·동작 명령을 함께 저장한 시연만 완료로 집계합니다.')+
   (motion?`\n현재 ${motion} · 시뮬 ${Number(s.episode_sim_time_s||0).toFixed(1)}초`:'')+
   (s.render_and_save_fps?`\n시뮬 데이터 20Hz / 실제 렌더·저장 ${s.render_and_save_fps.toFixed(1)} 프레임쌍/초 · 실시간 대비 ${s.simulation_realtime_factor.toFixed(2)}배`:'')+
   (s.preview_age_s!==undefined?`\n마지막 수집 프레임: ${s.preview_age_s.toFixed(1)}초 전 · 웹 미리보기 최대 4회/초`:'');
  if(s.last_capture_time&&s.preview_frame!==simPreviewId){
   for(const role of ['top','wrist','side']){
    if(!(s.preview_roles||['top','wrist']).includes(role))continue;
    const r=await fetch(`/api/sim-collection/frame/${role}.jpg?t=${s.preview_frame}`,{cache:'no-store'});
    if(!r.ok)continue;
    const url=URL.createObjectURL(await r.blob()),decoded=new Image();decoded.src=url;await decoded.decode();
    const img=document.querySelector('#sim-'+role);img.src=url;img.hidden=false;
    document.querySelector('#sim-'+role+'-wait').hidden=true;
    if(simPreviewUrls[role])URL.revokeObjectURL(simPreviewUrls[role]);simPreviewUrls[role]=url;
   }
   simPreviewId=s.preview_frame;
  }
 }catch(e){document.querySelector('#collection-phase').textContent=e.message;}
 setTimeout(updateSimCollection,250);
}
updateSimCollection();

async function updateSimRecording(){
 try{
  const r=await fetch('/api/sim-recording/latest',{cache:'no-store'});
  if(r.ok){const s=await r.json();if(s.available){
   document.querySelector('#sim-recording').hidden=false;
   const video=document.querySelector('#sim-recording-video');
   if(video.dataset.file!==s.filename){video.src=s.url;video.dataset.file=s.filename;}
   document.querySelector('#sim-recording-note').textContent=`상단·손목·고정 대각 동시 녹화 · ${s.duration_s.toFixed(1)}초 · X→Y→Z 전체 경로 · 시뮬 시간 기준 재생`;
  }}
 }catch(e){/* Recording availability is independent of the live simulation. */}
 setTimeout(updateSimRecording,3000);
}
updateSimRecording();
