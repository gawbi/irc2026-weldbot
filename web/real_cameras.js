const $=s=>document.querySelector(s);
// Capture/HTTP/decode/draw are separate clocks and rates. One request per camera.
const timing=window.cameraTiming={};
for(const role of ['top','wrist'])timing[role]={drawn:0,rejected:0,duplicates:0,busy:false};
const previewBudgetMs=500;
async function preview(role){
 const m=timing[role],img=$(`#${role}-image`),placeholder=$(`#${role}-placeholder`);
 const started=performance.now();m.busy=true;let url=null;
 try{
  const response=await fetch(`/api/cameras/live/${role}.jpg?t=${Date.now()}`,{cache:'no-store',signal:AbortSignal.timeout(1500)});
  if(!response.ok)throw Error(`영상 HTTP ${response.status}`);
  const id=Number(response.headers.get('X-Frame-Id')),stream=response.headers.get('X-Stream-Id');
  const age=Number(response.headers.get('X-Frame-Age-Ms')),verified=response.headers.get('X-Timestamp-Verified')==='true';
  const captureNs=Number(response.headers.get('X-Capture-Mono-Ns'));
  const blob=await response.blob();
  if(!Number.isFinite(age)||age<0)throw Error('프레임 시각 오류');
  if(stream===m.stream&&id<=m.frameId){m.duplicates++;return;}
  url=URL.createObjectURL(blob);const decoded=new Image();decoded.src=url;await decoded.decode();
  await new Promise(resolve=>requestAnimationFrame(()=>{
   // age at server send + full request/decode/draw duration is a conservative upper bound.
   const ageUpper=age+performance.now()-started;
   if(ageUpper>previewBudgetMs||document.hidden){m.rejected++;resolve();return;}
   if(m.url)URL.revokeObjectURL(m.url);
   img.src=url;m.url=url;url=null;img.hidden=false;placeholder.style.display='none';
   m.skipped=(m.skipped||0)+(stream===m.stream?Math.max(0,id-(m.frameId||id)-1):0);
   m.stream=stream;m.frameId=id;m.captureNs=captureNs;m.timestampVerified=verified;
   m.drawn++;m.drawAtMs=performance.now();m.ageUpperAtDrawMs=ageUpper;m.requestToDrawMs=m.drawAtMs-started;
   m.drawTimes=(m.drawTimes||[]).concat(m.drawAtMs).slice(-40);m.error=null;
   resolve();
  }));
 }catch(e){m.error=e.message;}
 finally{
  if(url)URL.revokeObjectURL(url);m.busy=false;
  // Slower consumers skip source frames; they never enqueue a sequence of HTTP requests.
  setTimeout(()=>preview(role),Math.max(0,250-(performance.now()-started)));
 }
}
function displayAge(role){const m=timing[role];return m.drawAtMs===undefined?Infinity:m.ageUpperAtDrawMs+performance.now()-m.drawAtMs;}
setInterval(()=>{
 for(const role of ['top','wrist'])if(displayAge(role)>previewBudgetMs){
  $(`#${role}-image`).hidden=true;
  const p=$(`#${role}-placeholder`);p.style.display='grid';p.textContent=timing[role].error||'표시 영상 만료 — 최신 프레임 대기';
 }
},100);
async function cameras(){
 try{
  const response=await fetch('/api/cameras/live/status',{cache:'no-store',signal:AbortSignal.timeout(1500)});if(!response.ok)throw Error(`HTTP ${response.status}`);
  const data=await response.json();let calibrated=true,live=true;
  for(const c of data.cameras){
   const m=timing[c.role],times=m.drawTimes||[];
   const drawFps=times.length>1?(times.length-1)*1000/(times.at(-1)-times[0]):0;
   $(`#${c.role}-state`).textContent=c.connected?'● 수신 중':'○ 연결 끊김';
   const warnings=[];if(c.mean_brightness!==null&&c.mean_brightness<40)warnings.push('영상 어두움');if(c.sharpness!==null&&c.sharpness<20)warnings.push('초점 확인');
   const calibration=c.intrinsics_calibrated&&c.extrinsics_calibrated;
   const shownAge=displayAge(c.role);
   $(`#${c.role}-info`).textContent=`실물 USB ${c.size?.join('×')||'—'} · 캡처 ${(c.capture_fps||0).toFixed(1)} / 웹 그리기 ${drawFps.toFixed(1)} fps
서버 프레임 나이: ${c.timestamp_verified?c.age_ms.toFixed(1)+'ms':'측정 불가'} · 표시 나이 상한: ${shownAge<=previewBudgetMs&&m.timestampVerified?shownAge.toFixed(0)+'ms':'영상 대기'}
프레임 #${m.frameId??'—'} · 웹 건너뜀 ${m.skipped||0} · 지연 폐기 ${m.rejected}
앱 버퍼 1장 · 모델: 미연결 (입력 어댑터 준비)
보정 파일: ${calibration?'있음':'없음'} · ${warnings.join(' / ')||'영상 수신 정상'}`;
   calibrated&&=calibration;live&&=c.connected;
  }
  $('#vision-state').textContent=(!live?'카메라 연결 복구 필요':!calibrated?'영상 수신 중 · 카메라 보정 필요':'보정 파일 있음 · 검출 검증 필요')+
   `
모델 입력: 최신 프레임만 / ${data.model_budget_ms}ms 초과 거부. 학습 모델·실제 추론은 아직 미연결.
표시 나이는 드라이버 시각부터 브라우저 그리기 요청까지의 보수적 상한입니다. 실제 디스플레이 발광 시각은 측정하지 않았습니다.`;
 }catch(e){$('#vision-state').textContent='카메라 상태 확인 실패: '+e.message;}
 setTimeout(cameras,500);
}
for(const role of ['top','wrist'])preview(role);
cameras();
