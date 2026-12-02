const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const C = require('../web/robotdog_nav/curve_controller.js');
const G = require('../web/robotdog_nav/grid_nav.js');

function run(sim) { for(let i=0;i<3601&&!sim.done;i++) sim.step(); return sim; }
test('straight route reaches goal and commands zero',()=>{
  const sim=run(new C.Simulation([{x:1,y:1},{x:1,y:2}],{x:1,y:1,h:0}));
  assert.equal(sim.reason,'arrived'); assert.equal(sim.command.v,0); assert.equal(sim.command.omega,0);
  assert.ok(Math.abs(sim.pose.x-1)<1e-9);
  assert.ok(sim.history.at(-1).v < .02);
});
test('curved route uses translation and yaw together and arrives',()=>{
  const points=Array.from({length:101},(_,i)=>{const t=i/100*Math.PI/2;return{x:1+.6*(1-Math.cos(t)),y:1+.6*Math.sin(t)};});
  const sim=run(new C.Simulation(points,{...points[0],h:0}));
  assert.equal(sim.reason,'arrived'); assert.ok(sim.history.some(c=>c.v>.03&&c.omega>.03));
  assert.ok(sim.maxCrossTrack<.08);
  for(let i=1;i<sim.history.length;i++) {
    assert.ok(Math.abs(sim.history[i].v-sim.history[i-1].v)<=.12*.05+1e-9);
    assert.ok(Math.abs(sim.history[i].omega-sim.history[i-1].omega)<=.6*.05+1e-9);
  }
});
test('initial reverse heading aligns then advances',()=>{
  const sim=run(new C.Simulation([{x:1,y:1},{x:1,y:2}],{x:1,y:1,h:Math.PI}));
  assert.equal(sim.reason,'arrived');
});
test('stale pose latches a stop',()=>{
  const sim=new C.Simulation([{x:1,y:1},{x:1,y:2}],{x:1,y:1,h:0});sim.step();
  for(let i=0;i<8;i++)sim.step(.05,{feedback:false});
  assert.equal(sim.reason,'stale_pose');assert.equal(sim.command.v,0);
  sim.step();assert.equal(sim.reason,'stale_pose');
});
test('lost commands expire even with fresh pose',()=>{
  const sim=new C.Simulation([{x:1,y:1},{x:1,y:2}],{x:1,y:1,h:0});sim.step();
  for(let i=0;i<8;i++)sim.step(.05,{commands:false});
  assert.equal(sim.reason,'command_expired');assert.equal(sim.command.v,0);
});
test('future or nonfinite feedback never creates movement',()=>{
  const points=[{x:1,y:1},{x:1,y:2}];
  assert.equal(new C.Follower(points).update({x:1,y:1,h:0},2,1).reason,'stale_pose');
  assert.equal(new C.Follower(points).update({x:NaN,y:1,h:0},1,1).reason,'stale_pose');
});
test('excessive cross-track error stops instead of chasing a distant path',()=>{
  const sim=new C.Simulation([{x:1,y:1},{x:1,y:2}],{x:2,y:1,h:0});sim.step();
  assert.equal(sim.reason,'off_path');assert.equal(sim.command.v,0);
});
test('collision guard stops before footprint reaches obstacle',()=>{
  const blocked=Array(100).fill(0);blocked[4*10+5]=1;
  const isFree=C.makeCollisionChecker({width:1,height:1,cell:.1,blocked,radius:.08});
  const sim=run(new C.Simulation([{x:.55,y:.2},{x:.55,y:.8}],{x:.55,y:.2,h:0},{isFree}));
  assert.equal(sim.reason,'collision');assert.ok(sim.trail.every(isFree));
});
test('provided map uses actual A* and smoothing and clears inflated body',()=>{
  const file=JSON.parse(fs.readFileSync(new URL('../web/robotdog_nav/maps/sample-3x3-one-obstacle.json',`file://${__filename}`)));
  const {map,robot,start,goal}=file, cols=Math.round(map.width_m/map.cell_m),rows=Math.round(map.height_m/map.cell_m);
  const radius=Math.hypot(robot.length_m/2,robot.width_m/2)+robot.margin_m;
  const result=G.astar(map.blocked,cols,rows,start,goal,(radius+map.cell_m*Math.SQRT2/2)/map.cell_m);
  assert.ok(result.path.length);
  const points=G.smooth(result.path,result.walls,cols,rows).map(([x,y])=>({x:(x+.5)*map.cell_m,y:(rows-y-.5)*map.cell_m}));
  const isFree=C.makeCollisionChecker({width:map.width_m,height:map.height_m,cell:map.cell_m,blocked:map.blocked,radius});
  const sim=run(new C.Simulation(points,{...points[0],h:file.heading_deg*Math.PI/180},{isFree,goalRadius:file.goal_radius_m}));
  assert.equal(sim.reason,'arrived');assert.ok(sim.trail.every(isFree));
  console.log(JSON.stringify({sample_map_seconds:sim.time,max_cross_track_m:sim.maxCrossTrack,steps:sim.history.length}));
});
test('live A* escapes an inflated start then keeps the remaining route outside inflation',()=>{
  const width=20,height=20,blocked=new Uint8Array(width*height),start=[11,10],goal=[16,10];
  blocked[10*width+10]=1;
  const result=G.astar(blocked,width,height,start,goal,2.5,{allowStartEscape:true});
  assert.ok(result.path.length, result.reason);
  assert.equal(result.escapeSteps,2);
  assert.equal(blocked[start[1]*width+start[0]],0);
  for(const [x,y] of result.path)assert.equal(blocked[y*width+x],0);
  for(const [x,y] of result.path.slice(result.escapeSteps))assert.equal(result.walls[y*width+x],0);
  assert.equal(result.path[0][0],start[0]);assert.equal(result.path[0][1],start[1]);
  assert.equal(result.path.at(-1)[0],goal[0]);assert.equal(result.path.at(-1)[1],goal[1]);
});
test('inflation escape is live-only and never permits a raw obstacle start or inflated goal',()=>{
  const width=20,height=20,blocked=new Uint8Array(width*height),start=[11,10],goal=[16,10];
  blocked[10*width+10]=1;
  assert.match(G.astar(blocked,width,height,start,goal,2.5).reason,/起点落在障碍膨胀区内/);
  assert.match(G.astar(blocked,width,height,start,[12,10],2.5,{allowStartEscape:true}).reason,/终点落在障碍膨胀区内/);
  blocked[start[1]*width+start[0]]=1;
  assert.match(G.astar(blocked,width,height,start,goal,2.5,{allowStartEscape:true}).reason,/当前位置落在地图障碍格内/);
});
test('live inflation escape fails closed when raw obstacles seal the pose in',()=>{
  const width=15,height=15,blocked=new Uint8Array(width*height),start=[7,7],goal=[2,2];
  for(const [x,y] of [[6,7],[8,7],[7,6],[7,8]])blocked[y*width+x]=1;
  const result=G.astar(blocked,width,height,start,goal,1.1,{allowStartEscape:true});
  assert.equal(result.path.length,0);
  assert.match(result.reason,/没有不穿过地图障碍的退出路线/);
});
