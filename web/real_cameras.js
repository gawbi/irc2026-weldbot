const $=s=>document.querySelector(s);
const timing=window.cameraTiming={};
const roles=['front','wrist','top'];const inferenceRoles=new Set(['top','wrist']);
for(const role of roles)timing[role]={drawn:0,rejected:0,duplicates:0,busy:false};
const previewBudgetMs=500;
function yoloEnabled(){return $('#real-yolo').checked;}
function inferenceLabel(role,label){
 const el=$(`#${role}-yolo-state`);el.textContent=label;
 el.style.color=label==='검출'?'#8edfc2':label==='추론 오류'?'#ff8b8b':'#9aaabc';
}
function age(frame){return frame?frame.ageAtReady+performance.now()-frame.readyAt:Infinity;}
function prune(m){
 const keep=new Set([m.raw?.url,m.yolo?.url,m.display?.url]);
 for(const url of m.urls||[])if(!keep.has(url)){URL.revokeObjectURL(url);m.urls.delete(url);}
}
async function readFrame(role,kind){
 const m=timing[role],started=performance.now();let url=null;
 try{
  const response=await fetch(`/api/cameras/${kind==='yolo'?'yolo':'live'}/${role}.jpg?t=${Date.now()}`,{cache:'no-store',signal:AbortSignal.timeout(1000)});
  if(!response.ok)return;
  const id=Number(response.headers.get('X-Frame-Id')),stream=response.headers.get('X-Stream-Id');
  const previous=m[kind];
  if(previous?.stream===stream&&id<=previous.id){m.duplicates++;return;}
  const sourceAge=Number(response.headers.get('X-Frame-Age-Ms'));
  const captureNs=Number(response.headers.get('X-Capture-Mono-Ns'));
  const verified=response.headers.get('X-Timestamp-Verified')==='true';
  if(!Number.isFinite(sourceAge)||sourceAge<0)return;
  const blob=await response.blob();url=URL.createObjectURL(blob);
  const image=new Image();image.src=url;await image.decode();
  const ageAtReady=sourceAge+performance.now()-started;
  if(ageAtReady>=previewBudgetMs){m.rejected++;return;}
  m.urls??=new Set();m.urls.add(url);
  m[kind]={url,id,stream,captureNs,verified,kind,readyAt:performance.now(),ageAtReady,
   state:response.headers.get('X-Inference-State')==='detected'?'검출':'미검출'};
  url=null;prune(m);
 }catch(error){m.error=error.message;}
 finally{if(url)URL.revokeObjectURL(url);}
}
function render(role){
 const m=timing[role];if(document.hidden)return;
 let next=null;
 const y=yoloEnabled()?m.yolo:null;
 // Prefer completed inference. Keep a fresh raw frame ready in a separate
 // single slot, so inference gaps never insert a blank frame into live video.
 const newer=frame=>!m.display||frame.captureNs>=m.display.captureNs;
 if(y&&age(y)<350&&newer(y))next=y;
 else if(age(m.display)<350&&(!(!yoloEnabled()&&m.display.kind==='yolo')))return;
 else if(m.raw&&age(m.raw)<400&&newer(m.raw))next=m.raw;
 if(next){
  if(next!==m.display){
   const img=$(`#${role}-image`);img.src=next.url;img.hidden=false;
   $(`#${role}-placeholder`).style.display='none';m.display=next;
   m.stream=next.stream;m.frameId=next.id;m.kind=next.kind;m.captureNs=next.captureNs;
   m.timestampVerified=next.verified;m.ageUpperAtDrawMs=age(next);m.drawAtMs=performance.now();m.drawn++;m.error=null;
   if(next.kind==='yolo'){m.lastInferenceAtMs=performance.now();m.inferenceState=next.state;inferenceLabel(role,next.state);}
   prune(m);
  }
 }else if(age(m.display)>450){
  $(`#${role}-image`).hidden=true;
  const placeholder=$(`#${role}-placeholder`);placeholder.style.display='grid';placeholder.textContent='연결 대기';
 }
}
async function preview(role){
 const m=timing[role],started=performance.now();m.busy=true;
 try{
  if(!document.hidden){
   await Promise.allSettled([readFrame(role,'raw'),...(yoloEnabled()&&inferenceRoles.has(role)?[readFrame(role,'yolo')]:[])]);
   render(role);
  }
 }finally{m.busy=false;setTimeout(()=>preview(role),Math.max(0,125-(performance.now()-started)));}
}
setInterval(()=>{for(const role of roles)render(role);},50);
async function cameras(){
 try{
  const options={cache:'no-store',signal:AbortSignal.timeout(1500)};
  const [response,yResponse]=await Promise.all([fetch('/api/cameras/live/status',options),fetch('/api/cameras/yolo/status',options)]);
  if(!response.ok)throw Error('Camera unavailable');const data=await response.json();
  const yolo=yResponse.ok?await yResponse.json():{cameras:{}};
  for(const c of data.cameras){
   $(`#${c.role}-state`).textContent=c.connected?'수신 중':'연결 끊김';
   const y=yolo.cameras[c.role],m=timing[c.role];
   if(!c.connected){inferenceLabel(c.role,'연결 없음');continue;}
   if(!inferenceRoles.has(c.role)){inferenceLabel(c.role,'YOLO 미설정');continue;}
   if(y?.ready){m.lastInferenceAtMs=performance.now();inferenceLabel(c.role,y.detections.drawn_segments>0?'검출':'미검출');continue;}
   // Text describes the latest completed inference, not each image expiry.
   if(y?.reason!=='inference_error'&&performance.now()-(m.lastInferenceAtMs||-Infinity)<1200)continue;
   inferenceLabel(c.role,y?.reason==='inference_error'?'추론 오류':y?.reason==='stale_result'||y?.reason==='inference_too_old'?'추론 지연':'추론 대기');
  }
 }catch(error){for(const role of roles){$(`#${role}-state`).textContent='연결 대기';inferenceLabel(role,'추론 대기');}}
 setTimeout(cameras,500);
}
$('#real-yolo').onchange=()=>{for(const role of roles)render(role);};
for(const role of roles)preview(role);
cameras();
