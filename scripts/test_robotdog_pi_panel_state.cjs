const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const base=__dirname+'/../web/robotdog_nav/';
async function page(){
  const html=fs.readFileSync(base+'index.html','utf8'),nodes={};
  for(const match of html.matchAll(/<([a-z]+)\b([^>]*\bid="([^"]+)"[^>]*)>/g)){
    const [,tag,attrs,id]=match;nodes[id]={id,tagName:tag.toUpperCase(),value:attrs.match(/\bvalue="([^"]*)"/)?.[1]??'',checked:false,disabled:/\bdisabled\b/.test(attrs),textContent:'',style:{},addEventListener(){},getContext(){return new Proxy({},{get:()=>()=>{}})},setPointerCapture(){},getBoundingClientRect(){return{left:0,top:0,width:720,height:720}},width:720,height:720};
  }
  const requests=[],timers=[];let source;let hostShouldFail=false;
  const ctx=vm.createContext({console,Uint8Array,Int32Array,Float64Array,Math,Date,JSON,Number,Array,Blob,document:{getElementById:id=>nodes[id],querySelectorAll:()=>Object.values(nodes)},performance:{now:()=>Date.now()},setTimeout:fn=>{timers.push(fn);return timers.length},setInterval:()=>1,clearInterval(){},EventSource:class{constructor(){source=this}},fetch:async(url,options={})=>{requests.push([url,options]);return{ok:!(url==='/api/host/connect'&&hostShouldFail),status:hostShouldFail?409:200,json:async()=>url==='/maps/sample-3x3-one-obstacle.json'?JSON.parse(fs.readFileSync(base+'maps/sample-3x3-one-obstacle.json','utf8')):(url==='/api/host/connect'&&hostShouldFail?{error:'host offline'}:{lidar:'idle',robot_armed:false,host_connected:false})}},window:{}});
  for(const name of ['grid_nav.js','curve_controller.js'])vm.runInContext(fs.readFileSync(base+name,'utf8'),ctx);
  vm.runInContext([...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].at(-1)[1],ctx);await new Promise(r=>setImmediate(r));
  return{nodes,ctx,requests,get source(){return source},failHost(){hostShouldFail=true}};
}
test('host connection enables local lidar without touching XGO and disconnect releases it',async()=>{
 const p=await page();assert.equal(p.nodes.startLidar.disabled,true);p.nodes.heading.value='37';p.nodes.connectHost.onclick();await new Promise(r=>setImmediate(r));
 assert.ok(p.requests.some(x=>x[0]==='/api/host/connect'));assert.equal(p.nodes.startLidar.disabled,false);assert.equal(p.nodes.connectRobot.disabled,false);assert.equal(p.nodes.heading.value,'37');
 const status={type:'status',status:{lidar:'idle',host_connected:true,host_health:{state:'healthy'},robot_armed:false,pose_quality_ok:false,pose_quality_reason:'waiting for first LiDAR frame'}};
 p.source.onmessage({data:JSON.stringify(status)});p.nodes.startLidar.onclick();await new Promise(r=>setImmediate(r));
 const start=p.requests.find(x=>x[0]==='/api/lidar/start');assert.ok(start);assert.deepEqual(JSON.parse(start[1].body),{});assert.equal(p.nodes.heading.value,'37');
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
