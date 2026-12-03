// scripts/planner.py::resample_path, from Conditional-Diffusion-for-Robot-Path-Planning.
// This is trajectory postprocessing, not neural diffusion inference.
export function resamplePath(path,n=64){
  if(!Number.isInteger(n)||n<2||!path.length||path.some(p=>p.length!==2||!p.every(Number.isFinite)))throw Error('Invalid path');
  if(path.length===1)return Array.from({length:n},()=>[...path[0]]);
  const cum=[0];for(let i=1;i<path.length;i++)cum.push(cum[i-1]+Math.hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]));
  const total=cum.at(-1);if(total<1e-8)return Array.from({length:n},()=>[...path[0]]);
  let j=0;return Array.from({length:n},(_,i)=>{const s=total*i/(n-1);while(j<path.length-2&&cum[j+1]<=s)j++;const d=cum[j+1]-cum[j],a=d?(s-cum[j])/d:0;return path[j].map((v,k)=>v+a*(path[j+1][k]-v));});
}
