'use strict';
const $ = s => document.querySelector(s);
let state = null, library = [], filter = 'all', counting = null, busy = false;
let arming = false, cancelArming = false;
const names = ['어깨 회전','어깨 들기','팔꿈치','손목 굽힘','손목 회전','손목 롤','그리퍼'];
let currentReview = null, reviewFrames = [], playTimer = null, frameIndex = 0;
for (const name of names) { const d=document.createElement('div');d.className='joint';const s=document.createElement('span');s.textContent=name;const b=document.createElement('strong');b.textContent='—';d.append(s,b);$('#joints').append(d); }
function message(text,error=false) { $('#message').textContent=text;$('#message').classList.toggle('error',error);$('#message').hidden=!text; }
async function api(path,body) {
  const response=await fetch(path,{cache:'no-store',signal:AbortSignal.timeout(15000),...(body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})});
  const data=await response.json();if(!response.ok)throw Error(typeof data.detail==='string'?data.detail:JSON.stringify(data.detail||data));return data;
}
async function action(fn) { if(busy)return;busy=true;try{await fn();}catch(e){message(e.message,true);}finally{busy=false;await refresh();} }
function clock(seconds){seconds=Math.max(0,Math.floor(seconds));return String(Math.floor(seconds/60)).padStart(2,'0')+':'+String(seconds%60).padStart(2,'0');}
for (const id of ['task','workpiece','seconds','countdown','goal']) {
  const saved=localStorage.getItem('collection-'+id);if(saved!==null)$('#'+id).value=saved;
  $('#'+id).addEventListener('change',()=>{localStorage.setItem('collection-'+id,$('#'+id).value);renderProgress();});
}
function renderProgress(){const count=library.filter(e=>e.training_approved===true).length;$('#success-count').textContent=count;$('#progress').max=Math.max(1,Number($('#goal').value)||20);$('#progress').value=count;}
async function preview(role){
  const img=$('#'+role),empty=$('#'+role+'-empty');const start=performance.now();
  try {
    const response=await fetch('/api/cameras/live/'+role+'.jpg',{cache:'no-store',signal:AbortSignal.timeout(1800)});
    if(!response.ok)throw Error('연결 대기');
    const age=Number(response.headers.get('X-Frame-Age-Ms'));
    const url=URL.createObjectURL(await response.blob());
    try {const decoded=new Image();decoded.src=url;await decoded.decode();if(!Number.isFinite(age)||age+performance.now()-start>500)throw Error('영상 만료');
      if(img.dataset.url)URL.revokeObjectURL(img.dataset.url);img.src=url;img.dataset.url=url;img.dataset.expires=String(performance.now()+500-age-(performance.now()-start));img.hidden=false;empty.hidden=true;
    }catch(error){URL.revokeObjectURL(url);throw error;}
  }catch(e){img.hidden=true;empty.hidden=false;empty.textContent=role==='top'?'상단 영상 연결 대기':'손목 영상 연결 대기';}
  setTimeout(()=>preview(role),180);
}
setInterval(()=>{for(const role of ['top','wrist'])if(performance.now()>Number($('#'+role).dataset.expires||0)){$('#'+role).hidden=true;$('#'+role+'-empty').hidden=false;}},100);
async function refresh(){
  try {
    const s=await api('/api/collection/status');state=s;
    const active=s.active;$('#record').disabled=!!active||!s.camera_ready||arming||counting!==null;$('#stop-record').disabled=!active&&!arming&&counting===null;
    $('#record-label').textContent=arming?'텔레옵 연결·녹화 준비 중':'● 녹화 시작';
    $('#stop-record').textContent=arming||counting!==null?'■ 녹화 준비 취소':'■ 녹화 종료';
    $('#teleop-toggle').textContent=s.teleop_owned?'텔레옵 끄기':s.telemetry.connected?'외부 텔레옵 연결 중':'텔레옵 켜기';
    $('#teleop-toggle').disabled=arming||counting!==null||(s.telemetry.connected&&!s.teleop_owned);
    $('#record-state').textContent=active?'● RECORDING':'STANDBY';$('#record-state').classList.toggle('active',!!active);
    $('#timer').textContent=clock(active?.elapsed_s||0);$('#frame-count').textContent=(active?.frames||0)+' 프레임';
    $('#storage').textContent='남은 공간 '+s.storage_free_gb+' GB';$('#rejections').textContent=JSON.stringify(active?.rejected||{},null,2);
    $('#record-help').textContent=active?'녹화 종료를 누르면 저장됩니다. 텔레옵은 계속 연결됩니다.':arming?'텔레옵 연결과 시작 자세 정렬을 기다립니다. 준비가 끝나면 카운트다운 뒤 녹화합니다.':'녹화 시작 시 텔레옵을 자동 연결합니다. 텔레옵 버튼으로 별도로 켜고 끌 수도 있습니다.';
    $('#blockers').replaceChildren(...s.blockers.map(text=>{const li=document.createElement('li');li.textContent=text;return li;}));
    $('#connect').disabled=!!active||arming||s.telemetry.connected||s.teleop_owned;
    $('#disconnect').disabled=!s.teleop_owned;
    $('#teleop-info').textContent=s.teleop_owned?'이 화면에서 시작한 텔레옵 연결 중':s.telemetry.connected?'기존 텔레옵 연결 사용 중':'두 팔 연결·전원 확인 후 시작하세요.';
    document.querySelectorAll('#joints strong').forEach((node,i)=>node.textContent=s.telemetry.state?Number(s.telemetry.state[i]).toFixed(1):'—');
    for(const id of ['task','workpiece','seconds','confirm'])$('#'+id).disabled=!!active||arming;
    if(s.error)message(s.error,true);
    if(s.last&&s.last.episode!==refresh.lastEpisode){refresh.lastEpisode=s.last.episode;message(s.last.frames+'프레임 저장 완료. 목록에서 재생하고 성공/실패를 검토하세요.'+(s.last.error?' '+s.last.error:''),!!s.last.error);await loadEpisodes();}
  }catch(e){state=null;$('#record').disabled=true;$('#connect').disabled=true;$('#teleop-toggle').disabled=true;$('#record-help').textContent='서버 연결 대기: '+e.message;}
}
async function refreshCameras(){
  try{const [s,setup]=await Promise.all([api('/api/cameras/live/status'),api('/api/setup/status')]);
    for(const c of s.cameras){const badge=$('#'+c.role+'-badge');badge.textContent=c.connected?(c.capture_fps<25?'LIVE · 낮은 FPS':'LIVE'):'연결 대기';badge.classList.toggle('ok',c.connected);$('#'+c.role+'-meta').textContent=c.size?c.size.join(' × ')+' · '+Number(c.capture_fps).toFixed(1)+' fps · '+Math.round(c.age_ms||0)+' ms':c.error||'USB 장치를 연결하세요.';}
    $('#confirmation').textContent=setup.profile.physical_mount_and_focus_confirmed?'장착·초점 확인 저장됨. 변경 시 다시 확인하세요.':'장착·작업 거리 초점 확인이 필요합니다.';
  }catch(e){$('#confirmation').textContent='설정 상태 조회 대기';}
}
$('#confirm').onclick=()=>action(async()=>{await api('/api/setup/confirm-cameras',{mount_fixed:$('#mount').checked,focus_checked:$('#focus').checked});message('카메라 설정과 기준 영상이 저장됐습니다.');await refreshCameras();});
$('#connect').onclick=()=>action(async()=>{await api('/api/collection/teleop/start',{operator_ready:$('#operator-ready').checked});message('텔레옵을 시작합니다. 자세 정렬 후 녹화 버튼이 활성화됩니다.');});
$('#disconnect').onclick=()=>action(async()=>{await api('/api/collection/teleop/stop',{});message('텔레옵을 정지했습니다. 팔은 마지막 자세를 유지합니다.');});
$('#teleop-toggle').onclick=()=>{if(state?.teleop_owned)$('#disconnect').click();else $('#connect').click();};
function cancelCount(){cancelArming=true;arming=false;if(counting!==null){clearInterval(counting);counting=null;}$('#count-overlay').hidden=true;refresh();}
function startCountdown(){
  let remaining=Number($('#countdown').value);$('#count-number').textContent=remaining;
  const start=()=>{cancelCount();action(async()=>{await api('/api/collection/start',{task:$('#task').value,workpiece:$('#workpiece').value,seconds:Number($('#seconds').value)});message('녹화 중입니다. 준비한 작업을 시연하세요.');});};
  if(remaining===0){start();return;}$('#count-overlay').hidden=false;$('#record').disabled=true;
  counting=setInterval(()=>{remaining--;$('#count-number').textContent=remaining;if(remaining<=0)start();},1000);
}
async function beginRecord(){
  if(!state?.camera_ready||state.active||counting!==null||arming||busy)return;
  if(!$('#task').value.trim()){message('작업 설명을 입력하세요.',true);return;}
  arming=true;cancelArming=false;refresh();
  try{
    if(!state.telemetry.connected&&!state.teleop_owned){
      await api('/api/collection/teleop/start',{operator_ready:$('#operator-ready').checked});
    }
    const deadline=performance.now()+25000;
    while(!cancelArming){
      await refresh();
      if(cancelArming)return;
      if(!state)throw Error('서버 연결이 끊겼습니다. 녹화는 시작하지 않았습니다.');
      if(state.error)throw Error(state.error);
      if(!state.camera_ready)throw Error('카메라 수신/확인 상태가 바뀌었습니다. 영상 확인 후 다시 시작하세요.');
      if(state.ready){startCountdown();return;}
      if(performance.now()>deadline)throw Error('텔레옵 준비 시간 초과. 두 팔의 전원·연결 상태와 로그를 확인하세요.');
      await new Promise(resolve=>setTimeout(resolve,300));
    }
  }catch(e){message(e.message,true);}
  finally{if(counting===null)arming=false;refresh();}
}
$('#record').onclick=beginRecord;$('#stop-record').onclick=()=>{if(arming||counting!==null){cancelCount();message('녹화 준비를 취소했습니다. 켜진 텔레옵은 별도 버튼으로 끌 수 있습니다.');return;}action(async()=>{await api('/api/collection/stop',{});await loadEpisodes();});};$('#cancel-count').onclick=cancelCount;
document.addEventListener('keydown',e=>{if(e.code==='Escape'&&(counting!==null||arming))cancelCount();if(e.code!=='Space'||e.repeat||/INPUT|SELECT|TEXTAREA|BUTTON/.test(e.target.tagName)||$('#review').open)return;e.preventDefault();if(state?.active||arming||counting!==null)$('#stop-record').click();else beginRecord();});
async function loadEpisodes(){try{const data=await api('/api/collection/episodes');library=data.episodes;$('#directory').textContent='저장 위치 · '+data.directory;renderEpisodes();renderProgress();}catch(e){message(e.message,true);}}
function renderEpisodes(){
  const list=$('#episode-list');list.replaceChildren();
  const shown=library.filter(e=>filter==='all'||(filter==='pending'&&e.success_review===null)||(filter==='success'&&e.training_approved===true)||(filter==='failure'&&e.success_review===false));
  for(const e of shown){const row=document.createElement('div');row.className='episode-row';const name=document.createElement('div');name.className='episode-name';name.textContent=new Date(e.created*1000).toLocaleString('ko-KR');const task=document.createElement('div');task.className='small muted';task.textContent=(e.task||'작업 설명 없음')+' · '+e.frames+'프레임';const tag=document.createElement('span');tag.className='episode-status';tag.textContent=!e.finished?'녹화/정리 중':e.success_review===true?'성공':e.success_review===false?'실패·제외':'검토 대기';if(e.success_review===true)tag.classList.add('success');if(e.success_review===false)tag.classList.add('failure');const btn=document.createElement('button');btn.className='secondary';btn.textContent='재생 · 검토';btn.disabled=!e.finished;btn.onclick=()=>openReview(e);row.append(name,task,tag,btn);list.append(row);}
  if(!shown.length){const p=document.createElement('p');p.className='empty';p.textContent='해당 에피소드가 없습니다. 새 시연을 녹화해 보세요.';list.append(p);}
}
for(const button of document.querySelectorAll('[data-filter]'))button.onclick=()=>{filter=button.dataset.filter;for(const b of document.querySelectorAll('[data-filter]'))b.setAttribute('aria-pressed',String(b===button));renderEpisodes();};
$('#refresh-list').onclick=loadEpisodes;
function pause(){clearTimeout(playTimer);playTimer=null;$('#play').textContent='▶ 재생';}
function showFrame(index){
  frameIndex=index;const f=reviewFrames[index];if(!f)return;$('#seek').value=index;
  for(const role of ['top','wrist'])$('#review-'+role).src='/api/collection/episodes/'+currentReview.episode+'/images/'+encodeURIComponent(f.images[role].split('/').pop());
  const elapsed=(f.state_read_ns[0]-reviewFrames[0].state_read_ns[0])/1e9;
  $('#play-time').textContent=elapsed.toFixed(1)+'초 · '+(index+1)+' / '+reviewFrames.length;
  $('#review-state').textContent='실측: '+f.state.map(n=>Number(n).toFixed(1)).join(' / ')+'\n전송: '+f.action.map(n=>Number(n).toFixed(1)).join(' / ');
}
async function openReview(episode){
  pause();currentReview=episode;reviewFrames=[];$('#review-title').textContent=new Date(episode.created*1000).toLocaleString('ko-KR');$('#review-task').textContent=episode.task;$('#review-note').value=episode.review_note||'';$('#review-error').textContent='';
  $('#quality').textContent=episode.recording_error?'수집 오류: '+episode.recording_error:episode.quality?.ok?'시간 정렬 검사 통과 · 실제 작업 완료 여부를 직접 검토하세요.':episode.quality?.reason?'시간 정렬 검사 실패: '+episode.quality.reason:'저장된 원본으로 재생합니다. 승인 시 시간 정렬을 다시 검사합니다.';
  $('#approve').disabled=!!episode.recording_error||episode.quality?.ok===false;
  for(const role of ['top','wrist'])$('#review-'+role).removeAttribute('src');$('#review').showModal();
  try{const data=await api('/api/collection/episodes/'+episode.episode+'/frames');if(currentReview!==episode)return;reviewFrames=data.frames;$('#seek').max=Math.max(0,reviewFrames.length-1);if(reviewFrames.length)showFrame(0);else $('#play-time').textContent='저장된 프레임 없음';}catch(e){$('#review-error').textContent=e.message;}
}
$('#seek').oninput=()=>{pause();showFrame(Number($('#seek').value));};
function playNext(){if(frameIndex>=reviewFrames.length-1){pause();return;}const delay=Math.min(1000,Math.max(10,(reviewFrames[frameIndex+1].state_read_ns[0]-reviewFrames[frameIndex].state_read_ns[0])/1e6));playTimer=setTimeout(()=>{showFrame(frameIndex+1);playNext();},delay);}
$('#play').onclick=()=>{if(playTimer!==null){pause();return;}if(!reviewFrames.length)return;if(frameIndex>=reviewFrames.length-1)showFrame(0);$('#play').textContent='Ⅱ 일시정지';playNext();};
$('#close-review').onclick=()=>$('#review').close();$('#review').addEventListener('close',()=>{pause();currentReview=null;});
async function saveReview(success){if(!currentReview||busy)return;busy=true;try{await api('/api/collection/episodes/'+currentReview.episode+'/review',{success,note:$('#review-note').value});$('#review').close();message(success?'성공 에피소드로 저장했습니다. 다음 시연을 준비하세요.':'실패 에피소드로 표시했습니다. 원본은 보존하고 학습에서 제외합니다.');await loadEpisodes();}catch(e){$('#review-error').textContent=e.message;}finally{busy=false;}}
$('#approve').onclick=()=>saveReview(true);$('#reject').onclick=()=>saveReview(false);
async function poll(){await refresh();setTimeout(poll,650);}async function pollCameras(){await refreshCameras();setTimeout(pollCameras,2500);}
preview('top');preview('wrist');poll();pollCameras();loadEpisodes();setInterval(loadEpisodes,10000);
