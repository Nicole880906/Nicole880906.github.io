// Body screw FK and chassis odometry ported from StateToTwe.m / NextState.m.
// Coordinates: x forward, y left, z up. Render adapters may change the up axis.
import {multiply} from './registration.mjs';
const I=()=>[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
const M=[[1,0,0,.033],[0,1,0,0],[0,0,1,.6546],[0,0,0,1]];
const Tb0=[[1,0,0,.1662],[0,1,0,0],[0,0,1,.0026],[0,0,0,1]];
export const bodyScrews=[[0,0,1,0,.033,0],[0,-1,0,-.5076,0,0],[0,-1,0,-.3526,0,0],[0,-1,0,-.2176,0,0],[0,0,1,0,0,0]];
export function screwExp(B,t){
  const [x,y,z,vx,vy,vz]=B,w=[[0,-z,y],[z,0,-x],[-y,x,0]],w2=multiply(w,w),v=[vx,vy,vz],out=I();
  for(let i=0;i<3;i++){for(let j=0;j<3;j++)out[i][j]=(i===j?1:0)+Math.sin(t)*w[i][j]+(1-Math.cos(t))*w2[i][j];out[i][3]=v[i]*t+(1-Math.cos(t))*w[i].reduce((s,a,j)=>s+a*v[j],0)+(t-Math.sin(t))*w2[i].reduce((s,a,j)=>s+a*v[j],0);}
  return out;
}
export function stateToTwe(state){
  const [p,x,y]=state,c=Math.cos(p),s=Math.sin(p),Tsb=[[c,-s,0,x],[s,c,0,y],[0,0,1,.0963],[0,0,0,1]];
  let arm=M;bodyScrews.forEach((B,i)=>arm=multiply(arm,screwExp(B,state[i+3])));return multiply(multiply(Tsb,Tb0),arm);
}
export function nextState(state,control,dt){
  const [phi,x,y]=state,u=control.slice(0,4),omega=control.slice(4),r=.0475/4,L=.235+.15;
  const a=r/L*(-u[0]+u[1]+u[2]-u[3])*dt,b=r*u.reduce((s,v)=>s+v,0)*dt,c=r*(-u[0]+u[1]-u[2]+u[3])*dt;
  const dx=Math.abs(a)<1e-9?b:(b*Math.sin(a)+c*(Math.cos(a)-1))/a,dy=Math.abs(a)<1e-9?c:(c*Math.sin(a)+b*(1-Math.cos(a)))/a;
  return [phi+a,x+Math.cos(phi)*dx-Math.sin(phi)*dy,y+Math.sin(phi)*dx+Math.cos(phi)*dy,...state.slice(3,8).map((v,i)=>v+omega[i]*dt),...state.slice(8,12).map((v,i)=>v+u[i]*dt)];
}
// The MATLAB max_speed argument is unused in the original. UI limits input speed.
export function jointPositions(state){
  const [phi,x,y]=state,c=Math.cos(phi),s=Math.sin(phi),base=multiply([[c,-s,0,x],[s,c,0,y],[0,0,1,.0963],[0,0,0,1]],Tb0);
  const Minv=[[1,0,0,-.033],[0,1,0,0],[0,0,1,-.6546],[0,0,0,1]],home=[[0,0,.147],[0,0,.147],[0,0,.302],[0,0,.437],[.033,0,.6546]];
  let prefix=I();const apply=(T,p)=>T.slice(0,3).map(row=>row[3]+p.reduce((s,v,i)=>s+row[i]*v,0));const points=[apply(base,[0,0,0])];
  for(let i=0;i<5;i++){points.push(apply(multiply(base,prefix),home[i]));prefix=multiply(prefix,multiply(multiply(M,screwExp(bodyScrews[i],state[i+3])),Minv));}
  points.push(stateToTwe(state).slice(0,3).map(r=>r[3]));return points;
}
