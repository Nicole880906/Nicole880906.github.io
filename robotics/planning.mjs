// Port of Nicole880906/Weighted_Astar_Dynamic_3D_Maps: astar.py,
// environment.py and collision_check.py. See SOURCE_MAP.md for revisions.
export const dims = [9, 5, 9];
export const key = (x,y,z) => `${x},${y},${z}`;
export function blockCollision(a,b,block) {
  let lo=-Infinity, hi=Infinity;
  for(let i=0;i<3;i++) {
    const d=b[i]-a[i];
    if(Math.abs(d)<1e-9) { if(a[i]<block[i]||a[i]>block[i+3]) return false; }
    else { const t=(block[i]-a[i])/d,u=(block[i+3]-a[i])/d; lo=Math.max(lo,Math.min(t,u)); hi=Math.min(hi,Math.max(t,u)); }
  }
  return !(hi<lo||hi<0||lo>1);
}
class Heap {
  a=[]; order=0;
  push(k,f,g) { const v={k,f,g,order:this.order++}; let i=this.a.length; this.a.push(v); while(i){let p=(i-1)>>1;if(!this.less(v,this.a[p]))break;this.a[i]=this.a[p];i=p;}this.a[i]=v; }
  less(a,b){return a.f<b.f||(a.f===b.f&&a.order<b.order)}
  pop(){const r=this.a[0],v=this.a.pop();if(this.a.length){let i=0;while(i*2+1<this.a.length){let j=i*2+1;if(j+1<this.a.length&&this.less(this.a[j+1],this.a[j]))j++;if(!this.less(this.a[j],v))break;this.a[i]=this.a[j];i=j;}this.a[i]=v;}return r;}
}
// Physical coordinates, 0.5 m neighbor spacing and 0.5 m goal tolerance match Python.
export function search3D(start,goal,boundary,blocks,epsilon=1,step=.5,tolerance=.5) {
  if(!Number.isFinite(epsilon)||epsilon<1||!Number.isFinite(step)||step<=0)throw Error('Invalid search parameters');
  const inside=p=>p.every((v,i)=>Number.isFinite(v)&&v>=boundary[i]&&v<=boundary[i+3]);
  const blocked=p=>blocks.some(b=>blockCollision(p,p,b));
  if(!inside(start)||!inside(goal)||blocked(start)||blocked(goal))return {path:[],expanded:new Set(),count:0,cost:Infinity};
  const k=p=>p.map(v=>+v.toFixed(4)).join(','), h=p=>Math.hypot(...p.map((v,i)=>v-goal[i]));
  const open=new Heap(), graph=new Map(), closed=new Set();const s=k(start);
  graph.set(s,{p:start,g:0,parent:null});open.push(s,epsilon*h(start),0);let count=0;
  // np.meshgrid's default xy indexing: y, x, then z varies fastest.
  const dirs=[];for(const y of [-step,0,step])for(const x of [-step,0,step])for(const z of [-step,0,step])if(x||y||z)dirs.push([x,y,z]);
  while(open.a.length){const u=open.pop(),n=graph.get(u.k);if(closed.has(u.k)||u.g!==n.g)continue;count++;closed.add(u.k);
    if(h(n.p)<=tolerance){const path=[];let p=u.k;while(p!==null){const node=graph.get(p);path.push(node.p);p=node.parent;}return {path:path.reverse(),expanded:closed,count,cost:n.g};}
    for(const d of dirs){const p=n.p.map((v,i)=>+(v+d[i]).toFixed(4)),v=k(p);if(!inside(p)||closed.has(v)||blocks.some(b=>blockCollision(n.p,p,b)))continue;const g=n.g+Math.hypot(...d);if(g<(graph.get(v)?.g??Infinity)){graph.set(v,{p,g,parent:u.k});open.push(v,g+epsilon*h(p),g);}}
  }
  return {path:[],expanded:closed,count,cost:Infinity};
}
// UI adapter: original 0.5 m grid; require the exact goal voxel rather than stopping
// one cell short. Obstacle boxes correspond to the rendered cubes (0.82 cell width).
export function plan3D(blocked,weight=1,start=[0,0,0],goal=[8,4,8],size=dims){
  const scale=p=>p.map(v=>v*.5), boxes=[...blocked].map(k=>{const p=scale(k.split(',').map(Number));return [...p.map(v=>v-.205),...p.map(v=>v+.205)];});
  const r=search3D(scale(start),scale(goal),[0,0,0,...size.map(v=>(v-1)*.5)],boxes,weight,.5,1e-8);
  const ui=p=>p.split(',').map(v=>Math.round(Number(v)*2)).join(',');
  return {...r,path:r.path.map(p=>key(...p.map(v=>Math.round(v*2)))),expanded:new Set([...r.expanded].map(ui))};
}
