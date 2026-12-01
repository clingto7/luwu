// Execute the real page handlers against a minimal DOM; no browser or hardware.
const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const base=__dirname+'/../web/robotdog_nav/';
async function page(){
  const html=fs.readFileSync(base+'index.html','utf8'),nodes={};
  for(const match of html.matchAll(/<([a-z]+)\b([^>]*\bid="([^"]+)"[^>]*)>/g)){
    const [,tag,attrs,id]=match;
    nodes[id]={id,tagName:tag.toUpperCase(),value:attrs.match(/\bvalue="([^"]*)"/)?.[1]??'',disabled:/\bdisabled\b/.test(attrs),textContent:'',style:{},
      addEventListener(){},getContext(){return new Proxy({},{get:()=>()=>{}})},setPointerCapture(){},
      getBoundingClientRect(){return{left:0,top:0,width:720,height:720}},width:720,height:720};
  }
  let now=0;const timers=new Map(),requests=[];
  const ctx=vm.createContext({console,Uint8Array,Int32Array,Float64Array,Math,Date,JSON,Number,Array,Blob,
    document:{getElementById:id=>nodes[id],querySelectorAll:s=>s==='button,input'?Object.values(nodes).filter(n=>['BUTTON','INPUT'].includes(n.tagName)):[]},
    performance:{now:()=>now},setTimeout:()=>0,setInterval:fn=>{const id=timers.size+1;timers.set(id,fn);return id},clearInterval:id=>timers.delete(id),
    EventSource:class{},fetch:async(url,options)=>{requests.push([url,options]);return{ok:true,json:async()=>JSON.parse(fs.readFileSync(base+'maps/sample-3x3-one-obstacle.json','utf8'))}},window:{}});
  for(const name of ['grid_nav.js','curve_controller.js','pose_anchor.js'])vm.runInContext(fs.readFileSync(base+name,'utf8'),ctx);
  vm.runInContext([...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].at(-1)[1],ctx);
  await new Promise(resolve=>setImmediate(resolve));
  return{nodes,ctx,requests,tick:()=>{now+=50;for(const fn of [...timers.values()])fn()},timers};
}
test('page runs actual sample simulation to arrival without motion requests',async()=>{
  const p=await page();p.nodes.simulate.onclick();
  assert.equal(p.nodes.connectRobot.disabled,true);assert.equal(p.nodes.startLidar.disabled,true);
  for(let i=0;i<3601&&p.timers.size;i++)p.tick();
  assert.match(p.nodes.simStatus.textContent,/已到达终点并停车/);
  assert.equal(p.nodes.simV.textContent,'0.000 m/s');assert.equal(p.nodes.connectRobot.disabled,false);
  assert.ok(p.requests.every(([,options])=>!options?.method));
});
test('feedback interruption and stop button stop only the simulation',async()=>{
  const p=await page();p.nodes.simulate.onclick();for(let i=0;i<10;i++)p.tick();
  p.nodes.freezeFeedback.onclick();for(let i=0;i<8;i++)p.tick();
  assert.match(p.nodes.simStatus.textContent,/反馈过期/);assert.equal(p.timers.size,0);
  p.nodes.simulate.onclick();p.tick();await p.nodes.stopRobot.onclick();
  assert.equal(p.timers.size,0);assert.ok(p.requests.every(([,options])=>!options?.method));
});
test('simulation refuses armed hardware and stops on live lidar state',async()=>{
  const p=await page();vm.runInContext('robotArmed=true',p.ctx);p.nodes.simulate.onclick();assert.equal(p.timers.size,0);
  vm.runInContext('robotArmed=false',p.ctx);p.nodes.simulate.onclick();
  vm.runInContext('setLidar("starting")',p.ctx);assert.equal(p.timers.size,0);
  assert.equal(p.nodes.heading.disabled,true);assert.equal(p.nodes.startLidar.disabled,true);
});
