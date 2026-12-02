// Question: is a binary metric grid with circular footprint inflation and A* a usable scene model for the short, preset navigation demo?
  const GridNav = (() => {
    const dirs = [[1,0,1],[-1,0,1],[0,1,1],[0,-1,1],[1,1,Math.SQRT2],[1,-1,Math.SQRT2],[-1,1,Math.SQRT2],[-1,-1,Math.SQRT2]];
    function inflate(blocked,w,h,r){
      const out=new Uint8Array(w*h), n=Math.ceil(r);
      for(let y=0;y<h;y++)for(let x=0;x<w;x++)if(x+.5<=r||y+.5<=r||w-x-.5<=r||h-y-.5<=r)out[y*w+x]=1;
      for(let y=0;y<h;y++)for(let x=0;x<w;x++)if(blocked[y*w+x])
        for(let dy=-n;dy<=n;dy++)for(let dx=-n;dx<=n;dx++)if(dx*dx+dy*dy<=r*r){const xx=x+dx,yy=y+dy;if(xx>=0&&yy>=0&&xx<w&&yy<h)out[yy*w+xx]=1;}
      return out;
    }
    function astar(blocked,w,h,start,goal,rCells,{allowStartEscape=false}={}){
      const walls=inflate(blocked,w,h,rCells), key=(x,y)=>y*w+x, s=key(...start), g=key(...goal), size=w*h;
      if(walls[g])return {path:[],reason:"终点落在障碍膨胀区内。",walls,escapeSteps:0};
      const startInside=Boolean(walls[s]);
      if(startInside&&!allowStartEscape)return {path:[],reason:"起点落在障碍膨胀区内。",walls,escapeSteps:0};
      if(startInside&&blocked[s])return {path:[],reason:"当前位置落在地图障碍格内，不能安全规划逃逸。",walls,escapeSteps:0};
      const open=[],came=new Int32Array(size).fill(-1),cost=new Float64Array(size).fill(Infinity),closed=new Uint8Array(size);
      const heuristic=(x,y)=>{const dx=Math.abs(goal[0]-x),dy=Math.abs(goal[1]-y);return Math.max(dx,dy)+(Math.SQRT2-1)*Math.min(dx,dy);};
      if(startInside){
        // Escape through raw-free cells in the inflated band. Ordinary A* may
        // only continue from a safe, uninflated cell and may never enter a
        // raw occupied cell.
        const depth=new Int32Array(size).fill(-1),queue=[s];depth[s]=0;
        for(let head=0;head<queue.length;head++){
          const cur=queue[head],x=cur%w,y=Math.floor(cur/w);
          for(const [dx,dy,step] of dirs){
            const nx=x+dx,ny=y+dy;if(nx<0||ny<0||nx>=w||ny>=h)continue;
            const ni=key(nx,ny);if(blocked[ni])continue;
            if(dx&&dy&&(blocked[key(x+dx,y)]||blocked[key(x,y+dy)]))continue;
            if(walls[ni]){
              if(depth[ni]!==-1)continue;
              depth[ni]=depth[cur]+1;came[ni]=cur;queue.push(ni);
            }else{
              const nc=depth[cur]+step;
              if(nc<cost[ni]){cost[ni]=nc;came[ni]=cur;open.push({i:ni,f:nc+heuristic(nx,ny)});}
            }
          }
        }
        if(!open.length)return {path:[],reason:"当前位置在障碍膨胀区内，且没有不穿过地图障碍的退出路线。",walls,escapeSteps:0};
      }else{
        cost[s]=0;open.push({i:s,f:heuristic(start[0],start[1])});
      }
      while(open.length){
        open.sort((a,b)=>a.f-b.f);const cur=open.shift().i;if(closed[cur])continue;
        if(cur===g){
          const path=[];let p=cur;while(p!==-1){path.push([p%w,Math.floor(p/w)]);p=came[p];}path.reverse();
          const escapeSteps=startInside?path.findIndex(([x,y])=>!walls[key(x,y)]):0;
          return {path,reason:"找到可行路径。",walls,escapeSteps:Math.max(0,escapeSteps)};
        }
        closed[cur]=1;const x=cur%w,y=Math.floor(cur/w);
        for(const [dx,dy,step] of dirs){
          const nx=x+dx,ny=y+dy;if(nx<0||ny<0||nx>=w||ny>=h)continue;
          const ni=key(nx,ny);if(walls[ni]||closed[ni])continue;
          if(dx&&dy&&(walls[key(x+dx,y)]||walls[key(x,y+dy)]))continue;
          const nc=cost[cur]+step;if(nc<cost[ni]){cost[ni]=nc;came[ni]=cur;open.push({i:ni,f:nc+heuristic(nx,ny)});}
        }
      }
      return {path:[],reason:"A* 找不到连通路线。",walls,escapeSteps:0};
    }
    function smooth(path,walls,w,h){
      if(path.length<3)return path;
      const visible=(a,b)=>{const d=Math.max(Math.abs(b[0]-a[0]),Math.abs(b[1]-a[1]))*4;for(let i=0;i<=d;i++){const t=d?i/d:0,x=Math.round(a[0]+(b[0]-a[0])*t),y=Math.round(a[1]+(b[1]-a[1])*t);if(x<0||y<0||x>=w||y>=h||walls[y*w+x])return false;}return true;};
      const shortcut=[path[0]];let i=0;while(i<path.length-1){let j=path.length-1;while(j>i+1&&!visible(path[i],path[j]))j--;shortcut.push(path[j]);i=j;}
      if(shortcut.length<3)return shortcut;
      // Round each visible-corner with a short quadratic Bezier. Points remain
      // in cell coordinates (fractional values are valid for the renderer and
      // controller), while every generated segment is checked against walls.
      const rounded=[shortcut[0]], radius=0.9;
      for(let k=1;k<shortcut.length-1;k++){
        const a=shortcut[k-1],b=shortcut[k],c=shortcut[k+1];
        const ix=a[0]-b[0],iy=a[1]-b[1], olen=Math.hypot(ix,iy);
        const ox=c[0]-b[0],oy=c[1]-b[1], ilen=Math.hypot(ox,oy);
        const trim=Math.min(radius,olen/3,ilen/3);
        if(trim<.25){rounded.push(b);continue;}
        const p=[b[0]+ix/olen*trim,b[1]+iy/olen*trim],q=[b[0]+ox/ilen*trim,b[1]+oy/ilen*trim];
        const arc=[p];
        for(let s=1;s<4;s++){const t=s/4,u=1-t;arc.push([u*u*p[0]+2*u*t*b[0]+t*t*q[0],u*u*p[1]+2*u*t*b[1]+t*t*q[1]]);}
        arc.push(q);let valid=true;for(let n=1;n<arc.length;n++)if(!visible(arc[n-1],arc[n])){valid=false;break;}
        if(valid)rounded.push(...arc);else rounded.push(b);
      }
      rounded.push(shortcut[shortcut.length-1]);
      for(let n=1;n<rounded.length;n++)if(!visible(rounded[n-1],rounded[n]))return shortcut;
      return rounded;
    }
    return {astar,smooth,inflate};
  })();
if (typeof module !== "undefined") module.exports = GridNav;
