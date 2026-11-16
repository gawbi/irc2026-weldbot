// Read only the current Isaac preview; consumers never queue old frames.
const simPreviewUrls={};let simPreviewId=null,simDataset=null,simPreviewMode=null;
const roles=['front','top','wrist'];let lastYoloId=null;
for(const button of document.querySelectorAll('[data-sim-fullscreen]'))button.onclick=async()=>{
 try{if(document.fullscreenElement)await document.exitFullscreen();else await button.closest('.camera-card').requestFullscreen();}
 catch(e){button.textContent='확대 불가';}
};
function waiting(role,label='연결 중'){
 document.querySelector('#sim-'+role).hidden=true;
 const placeholder=document.querySelector('#sim-'+role+'-wait');placeholder.hidden=false;placeholder.textContent=label;
 document.querySelector('#sim-'+role+'-state').textContent='';
}
for(const action of ['start','stop']){
 const button=document.querySelector('#sim-demo-'+action);
 if(button)button.onclick=async()=>{
  button.disabled=true;
  try{
   const response=await fetch('/api/sim-demo/'+action,{method:'POST'});
   if(!response.ok){const error=await response.json();throw Error(error.detail||'시연 요청 실패');}
  }catch(error){document.querySelector('#sim-demo-state').textContent=error.message;}
  finally{button.disabled=false;}
 };
}
function updateDemoStatus(s){
 const label=document.querySelector('#sim-demo-state');if(!label)return;
 if(s.policy_active){
  for(const action of ['start','stop'])document.querySelector('#sim-demo-'+action).disabled=true;
  label.textContent='';return;
 }
 if(s.teleop_active){
  for(const action of ['start','stop'])document.querySelector('#sim-demo-'+action).disabled=true;
  label.textContent='실물 텔레옵 연동';return;
 }
 const unavailable=!s.demo_available||s.preview_age_s>=5;
 document.querySelector('#sim-demo-start').disabled=unavailable||s.demo_state==='running';
 document.querySelector('#sim-demo-stop').disabled=unavailable||s.demo_state!=='running';
 if(!s.demo_available){label.textContent='시연 경로 준비 필요';return;}
 if(s.demo_state==='complete'){label.textContent='X→Y→Z 완료';return;}
 if(s.demo_state!=='running'){label.textContent=s.demo_state==='stopped'?'시연 정지':'시연 대기';return;}
 const seam=['X','Y','Z'][s.demo_seam_index]||'';
 const phase=s.laser?.welding_requested?seam+' 용접':s.demo_phase==='laser_close'?'집게 닫는 중':s.demo_phase==='laser_open'?'집게 여는 중':'이동';
 label.textContent=phase+' · 레이저 '+(s.laser?.on?'켬':'꺼짐');
}
async function updateSimCollection(){
 try{
  if(document.hidden)return;
  const response=await fetch('/api/sim-collection/status',{cache:'no-store',signal:AbortSignal.timeout(3000)});
  if(!response.ok)throw Error('Preview unavailable');const s=await response.json();updateDemoStatus(s);
  const useYolo=document.querySelector('#sim-yolo')?.checked;
  if(useYolo!==simPreviewMode){simPreviewMode=useYolo;simPreviewId=null;lastYoloId=null;}
  if(s.dataset!==simDataset){simDataset=s.dataset;simPreviewId=null;lastYoloId=null;roles.forEach(role=>waiting(role));}
  const stopped=s.policy_state==='stopped';
  const live=!stopped&&['preview','capturing'].includes(s.phase),fresh=s.preview_age_s<5;
  if(stopped)roles.forEach(role=>document.querySelector('#sim-'+role+'-state').textContent='정지 화면');
  if(live&&!fresh){roles.forEach(role=>waiting(role,'연결 대기'));return;}
  let yoloRoles=new Set();
  if(useYolo){
   const yResponse=await fetch('/api/sim-yolo/latest',{cache:'no-store',signal:AbortSignal.timeout(3000)});
   if(!yResponse.ok)throw Error('YOLO unavailable');const y=await yResponse.json();
   if(!document.querySelector('#sim-yolo')?.checked)return;
   if(y.ready){
    yoloRoles=new Set(roles.filter(role=>y.images[role]));
    const pair=lastYoloId===y.frame_id?[]:await Promise.all([...yoloRoles].map(async role=>{
     const decoded=new Image();decoded.src='data:image/jpeg;base64,'+y.images[role];await decoded.decode();return [role,decoded.src];
    }));
    if(!document.querySelector('#sim-yolo')?.checked)return;
    for(const [role,src] of pair){
     const img=document.querySelector('#sim-'+role);img.src=src;img.hidden=false;
     document.querySelector('#sim-'+role+'-wait').hidden=true;
     const count=y.detections[role]?.drawn_segments||0;
     const label=document.querySelector('#sim-'+role+'-state');
     label.textContent=count?'검출':'미검출';
     label.style.color=count?'#8edfc2':'#9aaabc';
    }
    lastYoloId=y.frame_id;
   }
  }
  if(s.last_capture_time&&s.preview_frame!==simPreviewId){
   for(const role of roles){
    if(!(s.preview_roles||roles).includes(role)||yoloRoles.has(role))continue;
    const r=await fetch(`/api/sim-collection/frame/${role}.jpg?t=${s.preview_frame}`,{cache:'no-store',signal:AbortSignal.timeout(3000)});
    if(!r.ok)continue;const url=URL.createObjectURL(await r.blob()),decoded=new Image();decoded.src=url;
    try{await decoded.decode();}catch(e){URL.revokeObjectURL(url);continue;}
    const img=document.querySelector('#sim-'+role);img.src=url;img.hidden=false;document.querySelector('#sim-'+role+'-wait').hidden=true;
    document.querySelector('#sim-'+role+'-state').textContent=stopped?'정지 화면':role==='front'&&useYolo?'YOLO 미설정':live&&useYolo?'—':'';
    if(simPreviewUrls[role])URL.revokeObjectURL(simPreviewUrls[role]);simPreviewUrls[role]=url;
   }
   simPreviewId=s.preview_frame;
  }
 }catch(e){roles.forEach(role=>waiting(role,'연결 대기'));}
 finally{setTimeout(updateSimCollection,250);}
}
updateSimCollection();
