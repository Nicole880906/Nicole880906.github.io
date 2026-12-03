// Ports of trajectories.py, p_controller.py and noiseless utils.car_next_state.
export const wrapAngle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
export function reference(k,name='circle'){
  const s=2*Math.PI*((k%100+100)%100)/100;
  const shape=t=>name==='ellipse'?[2*Math.cos(t),1.2*Math.sin(t)]:name==='lissajous'?[2*Math.sin(3*t+Math.PI/3),1.6*Math.sin(2*t)]:name==='rounded_rectangle'?[2.2*Math.sign(Math.cos(t))*Math.abs(Math.cos(t))**.5,1.5*Math.sign(Math.sin(t))*Math.abs(Math.sin(t))**.5]:[2*Math.cos(t),2*Math.sin(t)];
  const p=shape(s),q=shape(s+1e-6);return [...p,Math.atan2(q[1]-p[1],q[0]-p[0])];
}
export function pControl(state,ref,kv=.55,kw=1){return [clip(kv*Math.hypot(state[0]-ref[0],state[1]-ref[1]),.1,1),clip(kw*wrapAngle(ref[2]-state[2]),-1,1)];}
export function carNextState(state,[v,w],dt=.5){const a=w*dt/2,sinc=Math.abs(a)<1e-6?1-a*a/6:Math.sin(a)/a;return [state[0]+dt*sinc*Math.cos(state[2]+a)*v,state[1]+dt*sinc*Math.sin(state[2]+a)*v,state[2]+dt*w];}
// Exact stage cost from mpc.py, available as a diagnostic, not an MPC solver.
export function stageCost(state,ref,[v,w]){return 200*((state[0]-ref[0])**2+(state[1]-ref[1])**2)+10*(1-Math.cos(state[2]-ref[2]))**2+.8*(v*v+w*w);}
