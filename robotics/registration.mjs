// icp.py port. 2D closed-form proper Kabsch rotation is equivalent to the
// original SVD with reflection correction; exhaustive NN replaces scipy KDTree.
export const identity2=()=>[[1,0,0],[0,1,0],[0,0,1]];
export const transform2=(points,T)=>points.map(([x,y])=>[T[0][0]*x+T[0][1]*y+T[0][2],T[1][0]*x+T[1][1]*y+T[1][2]]);
export function multiply(a,b){return a.map(row=>b[0].map((_,j)=>row.reduce((s,v,k)=>s+v*b[k][j],0)));}
export function kabsch2D(z,m){
  if(z.length!==m.length||z.length<2)throw Error('Need matching point sets');
  const mean=p=>p.reduce((s,v)=>[s[0]+v[0]/p.length,s[1]+v[1]/p.length],[0,0]);const a=mean(z),b=mean(m);let dot=0,cross=0;
  z.forEach((p,i)=>{const x=p[0]-a[0],y=p[1]-a[1],u=m[i][0]-b[0],v=m[i][1]-b[1];dot+=x*u+y*v;cross+=x*v-y*u;});
  const angle=Math.atan2(cross,dot),c=Math.cos(angle),s=Math.sin(angle);
  return [[c,-s,b[0]-c*a[0]+s*a[1]],[s,c,b[1]-s*a[0]-c*a[1]],[0,0,1]];
}
export function icp(source,target,initial=identity2(),iterations=50,tolerance=1e-5){
  if(source.length<2||target.length<2||[...source,...target].some(p=>p.length!==2||!p.every(Number.isFinite)))throw Error('Need finite 2D point clouds');
  let T=initial.map(r=>[...r]),points=transform2(source,T),previous=Infinity,count=0;const history=[];
  for(let i=0;i<iterations;i++){
    let error=0;const matched=points.map(p=>{let best=Infinity,q;for(const v of target){const d=Math.hypot(p[0]-v[0],p[1]-v[1]);if(d<best){best=d;q=v;}}error+=best/points.length;return q;});
    history.push(error);if(Math.abs(previous-error)<tolerance)break;previous=error;
    const step=kabsch2D(points,matched);points=transform2(points,step);T=multiply(step,T);count++;
  }
  const residual=points.reduce((sum,p)=>sum+Math.min(...target.map(q=>Math.hypot(p[0]-q[0],p[1]-q[1])))/points.length,0);
  return {T,points,error:previous,residual,iterations:count,history};
}
