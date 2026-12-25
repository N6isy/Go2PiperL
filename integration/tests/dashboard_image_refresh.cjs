// Unit-test the real page script without a browser or any network/robot I/O.
const fs = require('fs');
const vm = require('vm');
const assert = require('assert').strict;
const path = require('path');
const performance = require('perf_hooks').performance;
class AbortController { constructor(){this.signal={}} abort(){} }
let available = false, fail = false, drawn = 0;
const elements = new Map();
const element = id => {
  if (!elements.has(id)) {
    const item = {clientWidth:640, clientHeight:480, naturalWidth:640,
      naturalHeight:480, style:{}, attributes:{}, events:{},
      addEventListener(name, handler){this.events[name]=handler},
      getAttribute(name){return this.attributes[name]},
      setAttribute(name,value){this.attributes[name]=value},
      getContext(){return {scale(){},clearRect(){},strokeRect(){drawn++},
        measureText(){return {width:20}},fillRect(){},fillText(){}}}};
    Object.defineProperty(item, 'src', {set(){queueMicrotask(()=>{if(item.onload)item.onload()})}});
    elements.set(id,item);
  }
  return elements.get(id);
};
const context = vm.createContext({console, performance, AbortController,
  URL:{createObjectURL(){return 'blob:test'},revokeObjectURL(){}},
  document:{getElementById:element},window:{addEventListener(){}},
  setTimeout(){return 1},clearTimeout(){},setInterval(){},
  fetch:async url=> {
    if (fail || url.includes('/api/status')) throw Error('test unavailable');
    return {ok:true,headers:{get:key=>key==='X-Frame-Age-S'?'0.1':String(available)},
      blob:async()=>({})};
  }});
vm.runInContext(fs.readFileSync(path.join(__dirname,'../dashboard/app.js'),'utf8'),context);
(async()=> {
  element('mapFocus').events.click();
  assert.equal(element('workspace').className,'workspace map-focused');
  assert.equal(element('mapFocus').textContent,'收起地图');
  element('mapFocus').events.click();
  assert.equal(element('workspace').className,'workspace');
  assert.equal(element('mapFocus').textContent,'展开地图');
  await vm.runInContext("refreshImage('front')",context);
  assert.equal(vm.runInContext("imageIsFresh('front')",context),false);
  vm.runInContext("status={front_age_s:10,front_fps:0,mission:{status:'stopped'}};feed('front')",context);
  assert.equal(element('frontAge').textContent,'任务已结束 · 当前无新画面');
  assert.equal(element('frontEmpty').hidden,false);
  vm.runInContext("status.mission.status='running';feed('front')",context);
  assert.equal(element('frontAge').textContent,'画面中断 · 10.0 秒',
    'active-task outages must remain visible, not be called an expected shutdown');
  vm.runInContext("boxState={when:performance.now(),data:{fresh:true,width:640,height:480},labels:[{bbox_xyxy:[1,2,20,30],accepted:true,label:'碗',confidence:.9,distance_m:.5}]};drawBoxes()",context);
  assert.equal(drawn,0,'placeholder must not receive detection boxes');
  available=true;
  await vm.runInContext("refreshImage('front')",context);
  assert.equal(vm.runInContext("imageIsFresh('front')",context),true);
  vm.runInContext("feed('front')",context);
  assert.equal(element('frontEmpty').hidden,true,'fresh real images hide the empty state');
  assert.ok(drawn>0,'fresh displayed image can show current detections');
  fail=true;
  await vm.runInContext("refreshImage('front')",context);
  assert.equal(vm.runInContext("imageIsFresh('front')",context),false);
  fail=false;
  await vm.runInContext("refreshImage('front')",context);
  assert.equal(vm.runInContext("imageIsFresh('front')",context),true,
    'next JPEG refresh must recover from a previous disconnect');
  await vm.runInContext("refreshImage('map')",context);
  assert.equal(vm.runInContext("imageIsFresh('map')",context),true);
  fail=true;
  await vm.runInContext("refreshImage('map')",context);
  assert.equal(vm.runInContext("imageIsFresh('map')",context),false);
  console.log('PASS: placeholder, stop-vs-outage message, fresh frame, connection loss, recovery, map freshness and layout toggle');
})().catch(error=>{console.error(error);process.exitCode=1});
