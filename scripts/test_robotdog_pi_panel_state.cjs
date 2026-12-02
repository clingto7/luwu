const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const base=__dirname+'/../web/robotdog_nav/';
async function page(){
  const html=fs.readFileSync(base+'index.html','utf8'),nodes={};
  for(const match of html.matchAll(/<([a-z]+)\b([^>]*\bid="([^"]+)"[^>]*)>/g)){
    const [,tag,attrs,id]=match;nodes[id]={id,tagName:tag.toUpperCase(),value:attrs.match(/\bvalue="([^"]*)"/)?.[1]??'',checked:false,disabled:/\bdisabled\b/.test(attrs),textContent:'',style:{},addEventListener(){},getContext(){return new Proxy({},{get:()=>()=>{}})},setPointerCapture(){},getBoundingClientRect(){return{left:0,top:0,width:720,height:720}},width:720,height:720};
  }
  const requests=[],timers=[];let source,lastBlob;let hostShouldFail=false,lidarSessionId=0;
  const ctx=vm.createContext({console,Uint8Array,Int32Array,Float64Array,Math,Date,JSON,Number,Array,Blob,URL:{createObjectURL:blob=>{lastBlob=blob;return'blob:test'},revokeObjectURL(){}},document:{getElementById:id=>nodes[id],querySelectorAll:()=>Object.values(nodes),createElement:()=>({click(){}})},performance:{now:()=>Date.now()},setTimeout:fn=>{timers.push(fn);return timers.length},setInterval:()=>1,clearInterval(){},EventSource:class{constructor(){source=this}},fetch:async(url,options={})=>{requests.push([url,options]);return{ok:!(url==='/api/host/connect'&&hostShouldFail),status:hostShouldFail?409:200,json:async()=>url==='/maps/sample-3x3-one-obstacle.json'?JSON.parse(fs.readFileSync(base+'maps/sample-3x3-one-obstacle.json','utf8')):(url==='/api/host/connect'&&hostShouldFail?{error:'host offline'}:url==='/api/lidar/start'?{started:true,session_id:++lidarSessionId}:{lidar:'idle',robot_armed:false,host_connected:false})}},window:{}});
  for(const name of ['grid_nav.js','curve_controller.js','pose_anchor.js'])vm.runInContext(fs.readFileSync(base+name,'utf8'),ctx);
  vm.runInContext([...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].at(-1)[1],ctx);await new Promise(r=>setImmediate(r));
  return{nodes,ctx,requests,get source(){return source},get lastBlob(){return lastBlob},failHost(){hostShouldFail=true}};
}
test('host, LiDAR, XGO arm and navigation remain distinct through SSE updates',async()=>{
 const p=await page();assert.equal(p.nodes.startLidar.disabled,true);p.nodes.heading.value='37';p.nodes.connectHost.onclick();await new Promise(r=>setImmediate(r));
 assert.ok(p.requests.some(x=>x[0]==='/api/host/connect'));assert.equal(p.nodes.startLidar.disabled,false);assert.equal(p.nodes.connectRobot.disabled,false);assert.equal(p.nodes.heading.value,'37');
 const status={type:'status',status:{lidar:'idle',host_connected:true,host_health:{state:'healthy'},robot_armed:false,pose_quality_ok:false,pose_quality_reason:'waiting for first LiDAR frame'}};
 p.source.onmessage({data:JSON.stringify(status)});p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));
 const start=p.requests.find(x=>x[0]==='/api/lidar/start');assert.ok(start);assert.deepEqual(JSON.parse(start[1].body),{});assert.equal(p.nodes.heading.value,'37');
 assert.equal(p.requests.some(x=>x[0]==='/api/robot/connect'),false);assert.equal(p.nodes.robotState.textContent,'XGO 未设防。');assert.match(p.nodes.hostState.textContent,/主机已连接/);
 const session=vm.runInContext('anchorSessionId',p.ctx);assert.equal(session,1);
 for(let i=0;i<10;i++)p.source.onmessage({data:JSON.stringify({type:'pose',session_id:session,pose:{x_m:0,y_m:0,yaw_deg:0,valid_points:200,valid_bins:120,index:i}})});
 vm.runInContext('path=[[7,52],[8,51]]',p.ctx);
 p.nodes.safeCheck.checked=true;p.nodes.connectRobot.onclick();await new Promise(r=>setImmediate(r));
 const arm=p.requests.find(x=>x[0]==='/api/robot/connect');assert.ok(arm);assert.deepEqual(JSON.parse(arm[1].body),{confirmed:true});assert.match(p.nodes.robotState.textContent,/已连接并设防/);
 vm.runInContext('navActive=true;renderRobotState("连续闭环导航中")',p.ctx);assert.match(p.nodes.robotState.textContent,/导航中/);
 p.source.onmessage({data:JSON.stringify({...status,status:{...status.status,lidar:'running',robot_armed:true,pose_quality_ok:true,pose_quality_reason:'ok'}})});
 assert.match(p.nodes.robotState.textContent,/导航中/);assert.match(p.nodes.lidarState.textContent,/运行中/);
 vm.runInContext('stopNavigation("测试停止")',p.ctx);await new Promise(r=>setImmediate(r));
 const stops=p.requests.filter(x=>x[0]==='/api/robot/stop');assert.equal(stops.length,1);
 await p.nodes.stopLidar.onclick();assert.equal(p.requests.filter(x=>x[0]==='/api/lidar/stop').length,1);
});
test('live navigation replans out of the inflation band instead of stopping at current pose',async()=>{
 const p=await page();
 vm.runInContext(`
  mapW=3;mapH=3;cell=.05;cols=60;rows=60;blocked=new Uint8Array(cols*rows);blocked[30*cols+30]=1;
  start=[10,50];goal=[50,10];pose={x:1.70,y:1.475,h:0};latestRaw={quality_ok:true};poseTimestamp=Date.now();
  isLive=true;robotArmed=true;navActive=true;path=[];smoothPath=[];lastPlanCellKey="";lastPlanAt=0;driveTick();
 `,p.ctx);
 await new Promise(r=>setImmediate(r));
 assert.ok(p.requests.some(x=>x[0]==='/api/continuous'));
 assert.equal(p.requests.some(x=>x[0]==='/api/robot/stop'),false);
 assert.match(p.nodes.planMsg.textContent,/路径先退出膨胀区/);
 assert.ok(vm.runInContext('escapeSteps>0',p.ctx));
});
test('host-connect failure keeps lidar disabled and can retry',async()=>{
 const p=await page();p.failHost();p.nodes.connectHost.onclick();await new Promise(r=>setImmediate(r));assert.equal(p.nodes.startLidar.disabled,true);
});

test('disconnect stops local lidar before host disconnect and disables lidar/navigation',async()=>{
 const p=await page();p.nodes.connectHost.onclick();await new Promise(r=>setImmediate(r));
 p.source.onmessage({data:JSON.stringify({type:'status',status:{lidar:'running',host_connected:true,host_health:{state:'healthy'},robot_armed:true,pose_quality_ok:true,pose_quality_reason:'ok'}})});
 p.nodes.disconnectHost.onclick();await new Promise(r=>setImmediate(r));await new Promise(r=>setImmediate(r));
 const calls=p.requests.filter(x=>x[0].startsWith('/api/')).map(x=>x[0]);
 assert.deepEqual(calls.slice(-1),['/api/host/disconnect']);
 assert.equal(p.nodes.startLidar.disabled,true);assert.equal(p.nodes.startNav.disabled,true);assert.equal(p.nodes.disconnectHost.disabled,true);
 assert.equal(calls.includes('/api/lidar/stop'),false);assert.equal(calls.includes('/api/robot/stop'),false);assert.equal(calls.includes('/api/robot/disconnect'),false);
});

test('anchor transform maps the first stable raw pose to selected 0, positive and negative headings across wrap',()=>{
 const a=require('../web/robotdog_nav/pose_anchor.js');
 for(const heading of [0,42,-73,179,-179]){
  const selected=a.snapshot({x:1.234,y:2.345},heading),raw={x_m:-.31,y_m:.27,yaw_deg:heading===179?-179:heading===-179?179:12};
  const mapped=a.mapPose(a.transform(selected,raw),raw);
  assert.ok(Math.abs(mapped.x-selected.x)<1e-12);assert.ok(Math.abs(mapped.y-selected.y)<1e-12);
  assert.ok(Math.abs(a.wrap(mapped.h-selected.h))<1e-12);
 }
 assert.equal(a.wrap(-179-179),2);assert.equal(a.wrap(179-(-179)),-2);
});

test('invalid anchor coordinates or heading are rejected before lidar start',async()=>{
 const a=require('../web/robotdog_nav/pose_anchor.js');
 assert.throws(()=>a.snapshot({x:NaN,y:1},0),/有限数字/);assert.throws(()=>a.snapshot({x:1,y:1},Infinity),/有限数字/);
 const p=await page();p.nodes.heading.value='';const starts=p.requests.filter(r=>r[0]==='/api/lidar/start').length;
 await p.nodes.startLidar.onclick();assert.equal(p.requests.filter(r=>r[0]==='/api/lidar/start').length,starts);
 assert.match(p.nodes.log.textContent,/有效的起点朝向/);
});

test('map export and import preserve a non-zero heading through the page handlers',async()=>{
 const p=await page();p.nodes.heading.value='-48';p.nodes.heading.onchange();p.nodes.exportMap.onclick();
 assert.ok(p.lastBlob);const exported=JSON.parse(await p.lastBlob.text());assert.equal(exported.heading_deg,-48);
 p.nodes.heading.value='0';p.nodes.heading.onchange();p.nodes.importMap.onchange({target:{files:[{text:async()=>JSON.stringify(exported)}],value:'map.json'}});
 await new Promise(r=>setImmediate(r));assert.equal(Number(p.nodes.heading.value),-48);
});

test('active session locks anchor edits; stop permits edits and next start snapshots new pose',async()=>{
 const p=await page();p.nodes.heading.value='25';p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));
 const original=JSON.stringify(vm.runInContext('anchorSelection',p.ctx));
 vm.runInContext('mode="start"; edit({clientX:600,clientY:100})',p.ctx);
 p.nodes.heading.value='80';p.nodes.heading.onchange();
 assert.equal(Number(p.nodes.heading.value),25);assert.equal(JSON.stringify(vm.runInContext('anchorSelection',p.ctx)),original);
 const requestCount=p.requests.length;const startBefore=JSON.stringify(vm.runInContext('start',p.ctx));p.nodes.applySize.onclick();p.nodes.sampleMap.onclick();
 await new Promise(r=>setImmediate(r));assert.equal(JSON.stringify(vm.runInContext('start',p.ctx)),startBefore);assert.equal(p.requests.length,requestCount);
 assert.equal(vm.runInContext('dims()',p.ctx),false);
 assert.equal(vm.runInContext('loadMapData({})',p.ctx),false);
 vm.runInContext('setLidar("running")',p.ctx);vm.runInContext('mode="start"; edit({clientX:600,clientY:100})',p.ctx);
 assert.equal(JSON.stringify(vm.runInContext('anchorSelection',p.ctx)),original);
 const stopping=p.nodes.stopLidar.onclick();assert.equal(vm.runInContext('anchorEditLocked',p.ctx),true);assert.equal(p.nodes.heading.disabled,true);await stopping;
 assert.equal(vm.runInContext('anchorSelection',p.ctx),null);
 vm.runInContext('mode="start"; edit({clientX:600,clientY:100})',p.ctx);p.nodes.heading.value='-35';p.nodes.heading.onchange();
 assert.equal(p.nodes.heading.value,'-35');p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));
 const next=vm.runInContext('anchorSelection',p.ctx);assert.equal(next.h,-35);assert.notEqual(JSON.stringify(next),original);
 for(let i=0;i<10;i++)vm.runInContext('applyOdom({x_m:0.4,y_m:-0.2,yaw_deg:359,valid_points:200,valid_bins:120,session_id:2,index:'+i+'})',p.ctx);
 const pose=vm.runInContext('pose',p.ctx);const base=vm.runInContext('startPose()',p.ctx);
  assert.ok(Math.abs(pose.x-base.x)<1e-12);assert.ok(Math.abs(pose.y-base.y)<1e-12);assert.ok(Math.abs(pose.h-base.h)<1e-12);
});

test('late pose from stopped session is discarded after stop and restart',async()=>{
 const p=await page();p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));const first=vm.runInContext('anchorSessionId',p.ctx);assert.equal(first,1);
 await p.nodes.stopLidar.onclick();assert.equal(vm.runInContext('pose',p.ctx),null);
 const oldEvent={type:'pose',session_id:first,pose:{x_m:9,y_m:9,yaw_deg:90,valid_points:200,valid_bins:120}};
 assert.doesNotThrow(()=>p.source.onmessage({data:JSON.stringify(oldEvent)}));assert.equal(vm.runInContext('pose',p.ctx),null);
 p.nodes.heading.value='61';p.nodes.heading.onchange();p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));const second=vm.runInContext('anchorSessionId',p.ctx);assert.equal(second,2);
 p.source.onmessage({data:JSON.stringify(oldEvent)});assert.equal(vm.runInContext('pose',p.ctx),null);
 for(let i=0;i<10;i++)p.source.onmessage({data:JSON.stringify({type:'pose',session_id:second,pose:{x_m:.2,y_m:-.1,yaw_deg:3,valid_points:200,valid_bins:120,index:i}})});
 const pose=vm.runInContext('pose',p.ctx),base=vm.runInContext('startPose()',p.ctx);
 assert.ok(Math.abs(pose.x-base.x)<1e-12);assert.ok(Math.abs(pose.y-base.y)<1e-12);assert.ok(Math.abs(pose.h-base.h)<1e-12);
});
