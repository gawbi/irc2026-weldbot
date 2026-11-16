const policyStop=document.querySelector('#policy-stop'),policyLabel=document.querySelector('#policy-state'),policyStart=document.querySelector('#policy-sim-start');
let pendingUntil=0;
policyStop.onclick=async()=>{
 try{const r=await fetch('/api/policy/stop',{method:'POST'});if(!r.ok)throw Error('정지 요청 실패');policyLabel.textContent='동작 정지 요청됨';}
 catch(e){policyLabel.textContent=e.message;}
};
if(policyStart)policyStart.onclick=async()=>{
 policyStart.disabled=true;pendingUntil=Date.now()+3000;policyLabel.textContent='ACT 가상 로봇 준비 중';
 const yolo=document.querySelector('#sim-yolo');if(yolo)yolo.checked=false;
 try{
  const r=await fetch('/api/policy/simulation/start',{method:'POST'});
  if(!r.ok){const error=await r.json();throw Error(error.detail||'ACT 시작 실패');}
 }catch(e){pendingUntil=0;policyStart.disabled=false;policyLabel.textContent=e.message;}
};
function policyText(s){
 const simulation=s.mode==='simulation'||s.mode==='native_isaac_closed_loop';
 const names={simulation:'ACT 가상 로봇 추론',native_isaac_closed_loop:'ACT 가상 로봇 추론',real_execute:'ACT 실물 실행',real_shadow:'ACT 실물 입력 추론',real_align:'실물 시작 자세 정렬',real_jog:'실물 관절 움직임 확인'};
 const name=names[s.mode]||'ACT 추론';
 if(s.active)return name+(s.phase==='initializing'?' 준비 중':s.frames?(s.mode==='simulation'?` · ${(s.frames/20).toFixed(2)}초 · ${s.frames}프레임`:` · ${s.frames}프레임`):'');
 if(s.phase!=='complete'||Date.now()/1000-s.time>600)return '';
 const reasons={predicted_collision:'충돌 예측으로 정지',measured_collision:'현재 자세 충돌 검사로 정지',web_stop:'사용자 정지',frame_limit:'시험 종료',duration_limit:'입력 추론 종료',returned:'원위치 복귀 완료'};
 return name+' · '+(reasons[s.stop_reason]||s.stop_reason||'정지')+(simulation&&s.frames?` (${(s.frames/20).toFixed(2)}초)`: '');
}
async function policyStatus(){
 try{
  const r=await fetch('/api/policy/status',{cache:'no-store',signal:AbortSignal.timeout(1500)}),s=await r.json();
  const pending=Date.now()<pendingUntil&&!s.active;
  policyStop.hidden=!s.active;
  policyStop.textContent=s.mode==='real_jog'?'■ 동작 정지':'■ ACT 정지';
  if(policyStart){policyStart.disabled=!!s.active||pending||!!s.simulation_start_blocked;policyStart.title=s.simulation_start_blocked||'';policyStart.textContent=s.active&&s.phase==='initializing'?'ACT 준비 중':'ACT 추론';}
  if(!pending)policyLabel.textContent=policyText(s);
 }catch(e){policyStop.hidden=true;policyLabel.textContent='추론 상태 연결 대기';}
 setTimeout(policyStatus,500);
}
policyStatus();
