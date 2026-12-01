/* Simulation-only. Metres, seconds; heading radians clockwise from map north.
 * No network or hardware access. Speeds are physical model units, NOT XGO units.
 */
const CurveNav = (() => {
  const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
  const wrap = x => Math.atan2(Math.sin(x), Math.cos(x));
  const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const validPose = p => p && [p.x, p.y, p.h].every(Number.isFinite);
  const zero = reason => ({v: 0, omega: 0, reason});

  function integrate(pose, command, dt) {
    const {v, omega} = command, h = pose.h + omega * dt;
    if (Math.abs(omega) < 1e-9)
      return {x: pose.x + v * Math.sin(pose.h) * dt, y: pose.y + v * Math.cos(pose.h) * dt, h};
    return {x: pose.x + v / omega * (Math.cos(pose.h) - Math.cos(h)),
      y: pose.y + v / omega * (Math.sin(h) - Math.sin(pose.h)), h};
  }

  class VelocityExecutor {
    constructor({maxV = .09, maxOmega = .25, acceleration = .12, angularAcceleration = .6, ttl = .25} = {}) {
      this.limits = {maxV, maxOmega, acceleration, angularAcceleration, ttl};
      this.stop();
    }
    stop() { this.target = null; this.command = zero('stopped'); }
    set(command, now) {
      if (![command.v, command.omega, now].every(Number.isFinite)) { this.stop(); return; }
      this.target = {v: clamp(command.v, 0, this.limits.maxV),
        omega: clamp(command.omega, -this.limits.maxOmega, this.limits.maxOmega), time: now};
    }
    step(now, dt) {
      if (!this.target || !Number.isFinite(now) || !(dt > 0 && dt <= .1) ||
          now < this.target.time || now - this.target.time > this.limits.ttl) {
        this.stop(); return zero('command_expired');
      }
      const approach = (a, b, limit) => a + clamp(b - a, -limit * dt, limit * dt);
      this.command = {v: approach(this.command.v, this.target.v, this.limits.acceleration),
        omega: approach(this.command.omega, this.target.omega, this.limits.angularAcceleration), reason: 'tracking'};
      return {...this.command};
    }
  }

  class Follower {
    constructor(points, {lookahead = .18, maxV = .09, maxOmega = .25, goalRadius = .08,
                        maxPoseAge = .25, maxCrossTrack = .35} = {}) {
      if (!points.length || points.some(p => !Number.isFinite(p.x) || !Number.isFinite(p.y)))
        throw Error('无有效路径');
      this.points = points.filter((p, i) => !i || dist(p, points[i-1]) > 1e-8).map(p => ({...p}));
      this.lengths = [0];
      for (let i = 1; i < this.points.length; i++)
        this.lengths.push(this.lengths[i-1] + dist(this.points[i], this.points[i-1]));
      this.total = this.lengths.at(-1); this.progress = 0; this.reason = null;
      Object.assign(this, {lookahead, maxV, maxOmega, goalRadius, maxPoseAge, maxCrossTrack});
    }
    at(s) {
      for (let i = 1; i < this.points.length; i++) if (s <= this.lengths[i]) {
        const t = clamp((s - this.lengths[i-1]) / (this.lengths[i] - this.lengths[i-1]), 0, 1);
        const a = this.points[i-1], b = this.points[i];
        return {x: a.x + t*(b.x-a.x), y: a.y + t*(b.y-a.y)};
      }
      return this.points.at(-1);
    }
    update(pose, poseTime, now) {
      if (this.reason) return zero(this.reason);
      if (!validPose(pose) || !Number.isFinite(poseTime) || !Number.isFinite(now) ||
          now < poseTime || now - poseTime > this.maxPoseAge) {
        this.reason = 'stale_pose'; return zero(this.reason);
      }
      let best = {error: dist(pose, this.at(this.progress)), s: this.progress};
      // Search only a local forward arc-length window, avoiding jumps at crossings.
      for (let i = 1; i < this.points.length; i++) {
        const lo = this.lengths[i-1], hi = this.lengths[i];
        if (hi < this.progress || lo > this.progress + this.lookahead*3) continue;
        const a = this.points[i-1], b = this.points[i], len = hi-lo;
        const t = clamp(((pose.x-a.x)*(b.x-a.x)+(pose.y-a.y)*(b.y-a.y))/(len*len),
          Math.max(0, (this.progress-lo)/len), Math.min(1, (this.progress+this.lookahead*3-lo)/len));
        const q = {x:a.x+t*(b.x-a.x), y:a.y+t*(b.y-a.y)}, error = dist(pose,q);
        if (error < best.error) best = {error, s:lo+t*len};
      }
      this.progress = best.s;
      if (best.error > this.maxCrossTrack) { this.reason = 'off_path'; return zero(this.reason); }
      const goalDistance = dist(pose, this.points.at(-1));
      if (goalDistance <= this.goalRadius && this.total-this.progress <= this.goalRadius*2) {
        this.reason = 'arrived'; return zero(this.reason);
      }
      const target = this.at(Math.min(this.total, this.progress+this.lookahead));
      const alpha = wrap(Math.atan2(target.x-pose.x, target.y-pose.y)-pose.h);
      const curvature = 2*Math.sin(alpha)/Math.max(.02,dist(pose,target));
      let v = Math.min(this.maxV, this.maxOmega/Math.max(1e-6,Math.abs(curvature)),
        Math.max(.008, (goalDistance-this.goalRadius)*.8));
      v *= Math.max(0, Math.cos(alpha));
      const omega = Math.abs(alpha) > Math.PI/3 ? clamp(alpha*1.5,-this.maxOmega,this.maxOmega)
        : clamp(v*curvature,-this.maxOmega,this.maxOmega);
      if (Math.abs(alpha) > Math.PI/3) v = 0; // initial heading can face away from the route
      return {v, omega, reason:'tracking', target, crossTrack:best.error, progress:this.progress};
    }
  }

  function makeCollisionChecker({width, height, cell, blocked, radius}) {
    const cols = Math.round(width/cell), rows = Math.round(height/cell);
    return p => {
      if (!validPose({...p,h:p.h??0}) || p.x-radius <= 0 || p.y-radius <= 0 ||
          p.x+radius >= width || p.y+radius >= height) return false;
      for (let gx = Math.max(0,Math.floor((p.x-radius)/cell)); gx <= Math.min(cols-1,Math.floor((p.x+radius)/cell)); gx++)
        for (let gy = Math.max(0,Math.floor((p.y-radius)/cell)); gy <= Math.min(rows-1,Math.floor((p.y+radius)/cell)); gy++) {
          if (!blocked[(rows-1-gy)*cols+gx]) continue;
          const dx = p.x-clamp(p.x,gx*cell,(gx+1)*cell), dy = p.y-clamp(p.y,gy*cell,(gy+1)*cell);
          if (dx*dx+dy*dy <= radius*radius) return false;
        }
      return true;
    };
  }

  function sweepFree(pose, command, duration, isFree) {
    const n = Math.max(1,Math.ceil(duration/.025));
    for (let i=0;i<=n;i++) if (!isFree(integrate(pose,command,duration*i/n))) return false;
    return true;
  }

  class Simulation {
    constructor(points, pose, {isFree = () => true, ...options} = {}) {
      this.pose = {...pose}; this.time = 0; this.poseTime = 0; this.commandTime = 0;
      this.follower = new Follower(points, options); this.executor = new VelocityExecutor(options);
      this.isFree = isFree; this.done = false; this.reason = 'tracking'; this.command = zero('starting');
      this.trail = [{...pose}]; this.history = []; this.maxCrossTrack = 0;
    }
    stop(reason='stopped') {
      this.done = true; this.reason = reason; this.executor.stop(); this.command = zero(reason);
      return this.command;
    }
    step(dt=.05, {feedback=true, commands=true} = {}) {
      if (this.done) return this.command;
      if (!(dt > 0 && dt <= .1)) return this.stop('invalid_tick');
      if (!this.isFree(this.pose)) return this.stop('collision');
      this.time += dt;
      if (feedback) this.poseTime = this.time;
      if (commands) {
        const desired = this.follower.update(this.pose,this.poseTime,this.time);
        if (desired.reason !== 'tracking') return this.stop(desired.reason);
        this.maxCrossTrack = Math.max(this.maxCrossTrack,desired.crossTrack);
        this.executor.set(desired,this.time);
      }
      const command = this.executor.step(this.time,dt);
      if (command.reason !== 'tracking') return this.stop(command.reason);
      // Predict current commanded arc, then also check the actual integration step.
      if (!sweepFree(this.pose,command,Math.max(dt,.4),this.isFree)) return this.stop('collision');
      this.pose = integrate(this.pose,command,dt); this.command = command;
      this.trail.push({...this.pose});
      this.history.push({t:this.time,...command});
      if (this.time > 180) return this.stop('timeout');
      return command;
    }
  }
  return {Follower, VelocityExecutor, Simulation, integrate, makeCollisionChecker, sweepFree};
})();
if (typeof module !== 'undefined') module.exports = CurveNav;
