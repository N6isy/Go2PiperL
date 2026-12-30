'use strict';
const $=id=>document.getElementById(id);
let status=null,received=0,boxState=null,stageHistory='',legSignature='';
const displayedFrames={};
function imageIsFresh(name){const f=displayedFrames[name];return !!f&&f.available&&(performance.now()-f.when)/1000+f.age<2;}
const duration=s=>{s=Math.max(0,Math.floor(s||0));let h=Math.floor(s/3600),m=Math.floor(s%3600/60),sec=s%60;return(h?h.toString().padStart(2,'0')+':':'')+m.toString().padStart(2,'0')+':'+sec.toString().padStart(2,'0')};
const number=(n,suffix='',digits=2)=>Number.isFinite(n)?n.toFixed(digits)+suffix:'—';
function feed(name){let age=status[name+'_age_s'],fps=status[name+'_fps']||0;let tag=$(name+'Age');const live=imageIsFresh(name);const ot=status.open_trash||null;const useOt=!!(ot&&(!status.mission||(ot.updated_at||0)>=(status.mission._mtime||0)));const ended=useOt?['stopped','completed','complete'].includes(ot.status):(status.mission&&['stopped','complete','completed'].includes(status.mission.status));const empty=$(name+'Empty');if(empty)empty.hidden=live;tag.className='feed-tag '+(live?'live':'stale');tag.textContent=live?'实时 · '+fps.toFixed(1)+' 帧/秒':ended&&name==='front'?'任务已结束 · 当前无新画面':age!==null&&age<2?'正在恢复画面连接':age===null?'未收到数据':'画面中断 · '+age.toFixed(1)+' 秒';}

function renderThermal(t){
  const fresh=!!(t&&t.fresh&&t.available);
  const level=fresh?(t.level||'normal'):'unknown';
  const levelText=level==='danger'?'高温禁行':level==='warn'?'温度偏高':level==='normal'?'温度健康':'等待遥测';
  const ageTag=$('thermalAge');
  if(ageTag){
    ageTag.className='feed-tag '+(fresh?'live':'stale');
    ageTag.textContent=fresh?('实时 · '+(t.age_s||0).toFixed(1)+'s 内'):(t&&t.age_s!=null?'遥测延迟 · '+t.age_s.toFixed(1)+' 秒':'等待 /lowstate 遥测');
  }
  const hTemp=$('headerTempBadge');
  if(hTemp){
    hTemp.className='badge '+(level==='danger'?'danger':level==='warn'?'warn':level==='normal'?'good':'neutral');
    hTemp.textContent=fresh?('狗温 '+t.max_temp_c+'°C · '+levelText):'狗温等待中';
  }
  const hBat=$('headerBatteryBadge');
  if(hBat){
    const soc=fresh&&Number.isFinite(t.soc_pct)?t.soc_pct:null;
    hBat.className='badge '+(soc===null?'neutral':soc<=20?'danger':soc<=35?'warn':'good');
    hBat.textContent=soc!==null?('电量 '+soc+'%'):'电量 —';
  }
  if($('go2MaxTemp'))$('go2MaxTemp').textContent=fresh?(t.max_temp_c+'°C'):'—';
  const pill=$('go2ThermalBadge');
  if(pill){pill.className='temp-pill '+level;pill.textContent=levelText;}
  if($('go2MaxMotor'))$('go2MaxMotor').textContent=fresh?('峰值位置：'+t.max_motor_label):'峰值位置：等待读取';
  if($('go2SportMode'))$('go2SportMode').textContent=fresh?(t.sport_label||'在线'):'等待运动状态';
  if($('go2RearHipTau'))$('go2RearHipTau').textContent=fresh?('双后髋峰值力矩：'+Number(t.rear_hip_peak_tau_nm||0).toFixed(1)+' Nm'+(t.joint_lock_strain?' · 锁腿高负荷!':'')):'双后髋峰值力矩：—';
  if($('go2Battery'))$('go2Battery').textContent=(fresh&&Number.isFinite(t.soc_pct))?(t.soc_pct+'%'):'—';
  if($('go2BatteryTemp'))$('go2BatteryTemp').textContent=(fresh&&Number.isFinite(t.battery_temp_c))?('电池 '+t.battery_temp_c+'°C'):'电池 —';
  if($('go2BoardTemp'))$('go2BoardTemp').textContent=(fresh&&Number.isFinite(t.board_temp_c))?('主板 NTC：'+t.board_temp_c+'°C'):'主板 NTC：—';
  if($('go2ThermalSummary'))$('go2ThermalSummary').textContent=fresh?t.summary:'等待 Go2 /lowstate 数据（请确认无线 DDS 环境已连接）…';

  const grid=$('go2LegGrid');
  if(!grid||typeof grid.replaceChildren!=='function')return;
  const legs=(t&&Array.isArray(t.legs)&&t.legs.length)?t.legs:[
    {code:'FR',name:'右前腿',max_temp_c:null,joints:[{name:'髋 Hip'},{name:'大腿 Thigh'},{name:'小腿 Calf'}]},
    {code:'FL',name:'左前腿',max_temp_c:null,joints:[{name:'髋 Hip'},{name:'大腿 Thigh'},{name:'小腿 Calf'}]},
    {code:'RR',name:'右后腿',max_temp_c:null,joints:[{name:'髋 Hip'},{name:'大腿 Thigh'},{name:'小腿 Calf'}]},
    {code:'RL',name:'左后腿',max_temp_c:null,joints:[{name:'髋 Hip'},{name:'大腿 Thigh'},{name:'小腿 Calf'}]}
  ];
  const sig=JSON.stringify([fresh,legs]);
  if(sig===legSignature)return;
  legSignature=sig;
  grid.replaceChildren();
  for(const leg of legs){
    const card=document.createElement('div');
    card.className='leg-card';
    const head=document.createElement('div');
    head.className='leg-head';
    const title=document.createElement('strong');
    title.textContent=leg.code+' · '+leg.name;
    const peak=document.createElement('span');
    peak.textContent=(fresh&&Number.isFinite(leg.max_temp_c))?('最高 '+leg.max_temp_c+'°C'):'— °C';
    head.append(title,peak);
    card.append(head);
    for(const j of (leg.joints||[])){
      const row=document.createElement('div');
      row.className='motor-row';
      const jName=document.createElement('span');
      jName.className='motor-name';
      jName.textContent=j.name;
      const barWrap=document.createElement('div');
      barWrap.className='motor-bar-wrap';
      const bar=document.createElement('div');
      bar.className='motor-bar';
      const fill=document.createElement('div');
      const jLevel=(fresh&&j.level)?j.level:'unknown';
      const pct=(fresh&&Number.isFinite(j.temp_c))?Math.max(8,Math.min(100,((j.temp_c-25)/50)*100)):0;
      fill.className='motor-bar-fill '+jLevel;
      fill.style.width=pct.toFixed(0)+'%';
      bar.append(fill);
      const tau=document.createElement('span');
      tau.className='motor-tau';
      tau.textContent=(fresh&&Number.isFinite(j.tau_nm))?('力矩 '+(j.tau_nm>=0?'+':'')+j.tau_nm.toFixed(1)+' Nm'):'力矩 —';
      barWrap.append(bar,tau);
      const val=document.createElement('span');
      val.className='motor-val '+jLevel;
      val.textContent=(fresh&&Number.isFinite(j.temp_c))?(j.temp_c+'°C'):'—';
      row.append(jName,barWrap,val);
      card.append(row);
    }
    grid.append(card);
  }
}

const OPEN_TRASH_LABELS={
  'crumpled paper ball':'废纸团','crumpled_paper_ball':'废纸团','paper ball':'废纸团',
  'yellow cube':'黄色立方体','yellow_cube':'黄色立方体','cube':'黄色立方体',
  'bowl':'碗','zucchini':'西葫芦','banana':'香蕉','open_target':'当前锁定目标',
  'unknown object':'未知物体(深度)','unknown_object':'未知物体(深度)'
};
const RL_FSM_CN={
  'PASSIVE':'趴卧待命','STAND_UP':'正在缓起','RL_ACTIVE':'行走控制中',
  'SIT_DOWN':'正在缓趴','ESTOP':'急停锁止','UNKNOWN':'未知状态'
};
const FSM_ORDER=['PATROL','APPROACH','LIE_GRASP','RETURN_BASKET','DOCK_BASKET','DROP_IN_BASKET'];
function formatTrashName(raw){
  const k=String(raw||'').trim().toLowerCase();
  return OPEN_TRASH_LABELS[k]||(raw||'目标物体');
}
function renderFsmStepper(v,ot){
  const wrap=$('fsmStepper');
  if(!wrap||typeof wrap.querySelectorAll!=='function')return;
  const code=String((v&&v.phase_code)||'').toUpperCase();
  const isDone=code==='COMPLETED'||(ot&&['completed','complete'].includes(ot.status));
  const isStopped=code==='STOPPED'||(ot&&ot.status==='stopped');
  const activeIdx=FSM_ORDER.indexOf(code);
  for(const el of wrap.querySelectorAll('.fsm-step')){
    const p=el.getAttribute('data-phase')||'';
    const idx=FSM_ORDER.indexOf(p);
    let cls='fsm-step';
    if(isDone){
      cls+=' done';
    }else if(isStopped){
      cls+=(idx===0?' stopped':'');
    }else if(activeIdx>=0){
      if(idx<activeIdx)cls+=' done';
      else if(idx===activeIdx)cls+=' active';
    }
    el.className=cls;
  }
}
function renderSafetyBadges(s){
  const rl=s.rl_bridge||{};
  const hRl=$('headerRlBadge');
  const fsmCn=RL_FSM_CN[String(rl.fsm_name||'').toUpperCase()]||(rl.fsm_name||'待机');
  if(hRl){
    if(rl.fresh){
      const tilt=Number.isFinite(rl.tilt_deg)?rl.tilt_deg:null;
      const pv=Number.isFinite(rl.power_v)?rl.power_v:null;
      const fsm=rl.fsm_name||'RL';
      const cls=(tilt!==null&&tilt>=24)||fsm==='ESTOP'?'danger':(tilt!==null&&tilt>=15)?'warn':(fsm==='RL_ACTIVE'?'good':'neutral');
      hRl.className='badge '+cls;
      hRl.textContent='底盘 '+fsmCn+(tilt!==null?' · 倾角 '+tilt.toFixed(1)+'°':'')+(pv!==null?' · '+pv.toFixed(1)+'V':'');
    }else if(rl.available){
      hRl.className='badge warn';
      hRl.textContent='底盘遥测延迟';
    }else{
      hRl.className='badge neutral';
      hRl.textContent='底盘未连接';
    }
  }
  const pArm=s.piper_arm||{};
  const hArm=$('headerArmBadge');
  if(hArm){
    if(pArm.connected){
      if(pArm.folded_carry){
        hArm.className='badge good';
        hArm.textContent='机械臂贴背安全';
      }else{
        hArm.className='badge warn';
        hArm.textContent='机械臂展开作业中';
      }
    }else{
      hArm.className='badge neutral';
      hArm.textContent='机械臂未连接';
    }
  }
  // RL 隔离域下如 /lowstate 暂未送达，则用新鲜 RL UDP 遥测补齐顶栏温度/电量/姿态展示
  const t=s.go2_thermal||{};
  if(!(t.fresh&&t.available)&&rl.fresh){
    const temp=Number.isFinite(rl.max_temp)?Math.round(rl.max_temp):null;
    const soc=Number.isFinite(rl.soc)?Math.round(rl.soc):null;
    if($('headerTempBadge')&&temp!==null){
      const lvl=temp>=65?'danger':temp>=55?'warn':'good';
      $('headerTempBadge').className='badge '+lvl;
      $('headerTempBadge').textContent='狗温 '+temp+'°C · '+(lvl==='danger'?'高温禁行':lvl==='warn'?'温度偏高':'温度健康');
    }
    if($('headerBatteryBadge')&&soc!==null){
      $('headerBatteryBadge').className='badge '+(soc<=20?'danger':soc<=35?'warn':'good');
      $('headerBatteryBadge').textContent='电量 '+soc+'%';
    }
    if($('go2MaxTemp')&&temp!==null)$('go2MaxTemp').textContent=temp+'°C';
    if($('go2Battery')&&soc!==null)$('go2Battery').textContent=soc+'%';
    if($('go2SportMode'))$('go2SportMode').textContent=fsmCn+(Number.isFinite(rl.tilt_deg)?' · 倾角 '+rl.tilt_deg.toFixed(1)+'°':'');
  }else if(rl.fresh&&$('go2SportMode')){
    $('go2SportMode').textContent=fsmCn+(Number.isFinite(rl.tilt_deg)?' · 倾角 '+rl.tilt_deg.toFixed(1)+'°':'');
  }
}

function render(s){status=s;received=performance.now();const v=s.view;
const ot=s.open_trash||null;
const useOpenTrash=!!(ot&&(!s.mission||(ot.updated_at||0)>=(s.mission._mtime||0)));
$('stage').textContent=v.stage;$('note').textContent=v.note;
if(useOpenTrash){
  const collected=Number(ot.collected_count||0);
  const target=Number(ot.target_count||0);
  $('completed').textContent=target>0?(collected+' / '+target):(collected+' 件');
  $('roundLabel').textContent=(ot.mode==='sweep'?'清场模式':'定额模式')+' · 尝试 '+(ot.total_attempts||0)+' 次';
  $('missionProgress').max=Math.max(1,target||collected||1);
  $('missionProgress').value=Math.max(0,Math.min($('missionProgress').max,collected));
}else{
  $('completed').textContent=v.completed+' / 3';$('roundLabel').textContent='第 '+v.round+' 轮';
  $('missionProgress').max=3;
  $('missionProgress').value=Math.max(0,Math.min(3,v.completed||0));
}
$('armLabel').textContent=v.arm_label;$('wristPhase').textContent=v.arm_label;$('payload').textContent=v.payload;$('armPose').textContent=v.pose;$('armNote').textContent=v.arm_note;
const pArm=s.piper_arm||{},jStrip=$('piperJoints');
if(jStrip){
  if(pArm.connected&&Array.isArray(pArm.q_deg)&&pArm.q_deg.length>=6){
    jStrip.textContent=pArm.q_deg.map((d,i)=>'J'+(i+1)+' '+Number(d).toFixed(1)+'°').join(' · ');
  }else{
    jStrip.textContent='J1..J6 实时关节角等待连接（18868）';
  }
}
renderThermal(s.go2_thermal);
renderSafetyBadges(s);
renderFsmStepper(v,useOpenTrash?ot:null);
$('visualMode').textContent=v.stage;$('targetPill').textContent='当前目标：'+v.target;
for(let name of ['front','wrist','map'])feed(name);
$('connection').textContent='监看已连接';$('connection').style.color='var(--accent)';
const classesTitle=$('classesTitle');
let classes=$('classes');
if(classes&&typeof classes.replaceChildren==='function'){
  classes.replaceChildren();
  if(useOpenTrash){
    if(classesTitle)classesTitle.textContent='开放世界抓取 · 定额与目标队列';
    const items=[];
    for(const item of (ot.collected_items||[])){
      items.push({name:formatTrashName(item.label||item.class_name),state:'已入篮 · '+(item.id||''),cls:'done'});
    }
    const seenIds=new Set((ot.collected_items||[]).map(x=>x.id).filter(Boolean));
    for(const ent of (ot.memory_entries||[])){
      if(!ent||ent.status==='GONE'||seenIds.has(ent.id))continue;
      const st=String(ent.status||'');
      if(st==='COLLECTED')continue;
      const stLabel=st==='IN_PROGRESS'?'正在靠近/抓取':st==='PICKED_IN_TRANSIT'?'已抓起返篮中':st==='CONFIRMED'?'已锁定待抓':st==='UNREACHABLE'?'不可达已跳过':st==='SKIP_TEMP'?'暂跳过待重试':'巡检候选中';
      const cls=(st==='IN_PROGRESS'||st==='PICKED_IN_TRANSIT')?'active':(st==='UNREACHABLE'||st==='SKIP_TEMP')?'skip':'';
      items.push({name:(ent.id?ent.id+' · ':'')+formatTrashName(ent.label),state:stLabel,cls});
    }
    if(!items.length){
      items.push({name:ot.stop_reason?'任务结束 ('+ot.stop_reason+')':'等待巡检发现目标',state:'已拾取 '+(ot.collected_count||0)+' 件',cls:ot.collected_count>0?'done':''});
    }
    for(const it of items.slice(0,9)){
      let div=document.createElement('div');div.className='class-item'+(it.cls?' '+it.cls:'');
      let a=document.createElement('strong'),b=document.createElement('small');
      a.textContent=it.name;b.textContent=it.state;div.append(a,b);classes.append(div);
    }
  }else{
    if(classesTitle)classesTitle.textContent='三类目标物体 · 处理状态';
    for(let c of v.classes){let div=document.createElement('div');div.className='class-item'+(c.completed?' done':c.state==='本轮处理中'&&s.mission&&s.mission.status!=='stopped'?' active':'');let a=document.createElement('strong'),b=document.createElement('small');a.textContent=c.name;b.textContent=(s.mission&&s.mission.status==='stopped'&&c.state==='本轮处理中')?'本轮中断，未完成':c.state;div.append(a,b);classes.append(div);}
  }
}
let visibleDetections=imageIsFresh('front')?v.detections:[];let detected=visibleDetections.find(d=>d.accepted)||visibleDetections[0]||{};$('detectionName').textContent=detected.label||'暂无新鲜识别结果';$('depth').textContent=number(detected.distance_m,' m');$('bearing').textContent=number(detected.bearing_deg,'°',1);$('confidence').textContent=Number.isFinite(detected.confidence)?(detected.confidence*100).toFixed(0)+'%':'—';
$('detectionNote').textContent=detected.label?detected.verification+' · 方框来自当前识别程序，旧结果会自动消失。':imageIsFresh('front')?'当前阶段未提供新鲜识别结果；不虚构识别框。':'当前无新鲜画面，已隐藏识别框；任务结束后需再次启动推流才能查看。';
boxState={data:s.perception,when:performance.now(),labels:v.detections};drawBoxes();
let pose=s.map_pose;$('mapPose').textContent=pose?'位置 '+pose[0].toFixed(2)+', '+pose[1].toFixed(2)+' m · 朝向 '+(pose[2]*180/Math.PI).toFixed(1)+'°':'定位暂不可用';
let key=JSON.stringify(s.timeline||[]);if(key!==stageHistory){stageHistory=key;let list=$('timeline');list.replaceChildren();for(let item of (s.timeline||[]).slice(-7)){let row=document.createElement('div');row.className='timeline-row'+(item.active?' active':'');let a=document.createElement('span'),b=document.createElement('span');a.textContent=item.label;b.textContent=duration(item.duration_s);row.append(a,b);list.append(row);}}
}
function drawBoxes(){let canvas=$('boxes'),video=$('frontVideo'),img=$('front'),ctx=canvas.getContext('2d');let ratio=window.devicePixelRatio||1,w=video.clientWidth,h=video.clientHeight;canvas.width=w*ratio;canvas.height=h*ratio;ctx.scale(ratio,ratio);ctx.clearRect(0,0,w,h);let p=boxState&&boxState.data;
if(!p||!p.fresh||!imageIsFresh('front')||performance.now()-boxState.when>1500)return;
let iw=img.naturalWidth||p.width,ih=img.naturalHeight||p.height,scale=Math.min(w/iw,h/ih),ox=(w-iw*scale)/2,oy=(h-ih*scale)/2;
for(let d of boxState.labels||[]){let box=d.bbox_xyxy;if(!box||box.length!==4)continue;let[x1,y1,x2,y2]=box;if(typeof ctx.setLineDash==='function')ctx.setLineDash(d.accepted?[]:[6,4]);ctx.strokeStyle=d.accepted?'#10b981':'#f59e0b';ctx.lineWidth=d.accepted?2.5:2;ctx.strokeRect(ox+x1*scale,oy+y1*scale,(x2-x1)*scale,(y2-y1)*scale);if(typeof ctx.setLineDash==='function')ctx.setLineDash([]);let extra=d.accepted?number(d.distance_m,'m'):(d.reject_reason||'已过滤');let label=d.label+' '+(d.confidence*100).toFixed(0)+'% · '+extra;ctx.font='600 12px system-ui';let tw=ctx.measureText(label).width+16,tx=Math.max(2,Math.min(w-tw-2,ox+x1*scale)),ty=Math.max(46,oy+y1*scale-24);ctx.fillStyle='rgba(255,255,255,0.94)';ctx.fillRect(tx,ty,tw,22);ctx.strokeRect(tx,ty,tw,22);ctx.fillStyle=d.accepted?'#047857':'#b45309';ctx.fillText(label,tx+8,ty+15);}}
async function poll(){const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),1500);try{let response=await fetch('/api/status',{cache:'no-store',signal:controller.signal});if(!response.ok)throw Error('页面服务不可用');render(await response.json());}catch(e){$('connection').textContent='页面连接中断';$('connection').style.color='var(--warning)';}finally{clearTimeout(timer);setTimeout(poll,350);}}
function clocks(){let v=status&&status.view;if(v){let extra=v.timer_running?Math.min(2,Math.max(0,(performance.now()-received)/1000)):0;$('total').textContent=duration(v.total_elapsed_s+extra);$('roundTime').textContent=duration(v.round_elapsed_s+extra);$('stageTime').textContent=duration(v.stage_elapsed_s+extra);for(let name of ['front','wrist','map'])feed(name);}if(boxState&&performance.now()-boxState.when>1500)drawBoxes();$('clock').textContent=new Date().toLocaleTimeString('zh-CN');}
$('mapFocus').addEventListener('click',()=>{const button=$('mapFocus'),focused=button.getAttribute('aria-pressed')!=='true';button.setAttribute('aria-pressed',String(focused));button.textContent=focused?'收起地图':'展开地图';$('workspace').className=focused?'workspace map-focused':'workspace';drawBoxes();});
const toggleBtn=$('toggleThermal');if(toggleBtn&&toggleBtn.addEventListener){toggleBtn.addEventListener('click',()=>{const grid=$('go2LegGrid'),open=toggleBtn.getAttribute('aria-expanded')!=='false';toggleBtn.setAttribute('aria-expanded',String(!open));toggleBtn.textContent=open?'展开关节明细':'收起关节明细';if(grid)grid.hidden=open;});}
$('fullscreen').addEventListener('click',()=>{if(document.fullscreenElement)document.exitFullscreen();else document.documentElement.requestFullscreen().catch(()=>{});});
async function refreshImage(name){const controller=new AbortController();const timer=setTimeout(()=>controller.abort(),2000);let url=null;
try{const response=await fetch('/'+name+'.jpg?t='+Date.now(),{cache:'no-store',signal:controller.signal});if(!response.ok)throw Error('image unavailable');const age=Number(response.headers.get('X-Frame-Age-S'));const available=response.headers.get('X-Frame-Available')==='true'&&Number.isFinite(age);url=URL.createObjectURL(await response.blob());const img=$(name);await new Promise((resolve,reject)=>{const timeout=setTimeout(()=>{img.onload=null;img.onerror=null;reject(Error('image decode timeout'))},2000);img.onload=()=>{clearTimeout(timeout);img.onload=null;img.onerror=null;resolve()};img.onerror=()=>{clearTimeout(timeout);img.onload=null;img.onerror=null;reject(Error('image decode failed'))};img.src=url});const previous=displayedFrames[name];displayedFrames[name]={available,age,when:performance.now(),url};if(previous&&previous.url)URL.revokeObjectURL(previous.url);url=null;if(name==='front')drawBoxes();
}catch(error){const previous=displayedFrames[name];if(previous)previous.available=false;if(name==='front')drawBoxes();}finally{clearTimeout(timer);if(url)URL.revokeObjectURL(url);setTimeout(()=>refreshImage(name),200);}}
window.addEventListener('resize',drawBoxes);for(let name of ['front','wrist','map'])refreshImage(name);
poll();setInterval(clocks,100);
