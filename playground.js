import {plan3D,key,dims,ik,rayHit,gait} from './algorithms.mjs';
// A single disposable renderer per open demo; the campus remains independent.
export async function mountPlayground(root,id){
 let stopped=false,cleanup=()=>{};const section=document.createElement('section');section.className='playground';root.append(section);if(id===1){section.classList.add('locomotion-animation');section.innerHTML='<h4>Locomotion Animation</h4><div class="demo-view" role="img" aria-label="Illustrative quadruped trotting animation"></div>';}else if(id===7){section.classList.add('locomotion-animation');section.innerHTML='<h4>Pick-and-place animation</h4><div class="demo-view" role="img" aria-label="youBot pick-and-place trajectory replay"></div><p class="gait-legend">Driven by Results/trajectory_best.csv from my youBot project (sped up · schematic mesh).</p>';}else{const title={2:'Robot arm — inverse kinematics',3:'LiDAR scanning lab',4:'3D Weighted A*'}[id];section.innerHTML=`<span class="eyebrow">DEMO</span><h3>${title}</h3><p class="demo-note">${id===4?'Source port: Nicole’s 26-neighbor Weighted A* · Euclidean cost · segment–box collision checks · 0.5 m grid.':'Educational geometry demo — the separate source-based lab below runs code ported from my repository.'}</p><div class="demo-view"></div><div class="demo-controls"></div><p class="demo-status" aria-live="polite"></p>`;}
 const view=section.querySelector('.demo-view'),controls=section.querySelector('.demo-controls'),status=section.querySelector('.demo-status')||{textContent:''};
 const dispose=()=>{stopped=true;cleanup()};
 try{const T=await import('three');if(stopped||!section.isConnected)return dispose;const renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,1.5));view.append(renderer.domElement);const scene=new T.Scene();scene.background=new T.Color(0xe6eee6);const camera=new T.PerspectiveCamera(42,1,.1,100);camera.position.set(10,9,12);camera.lookAt(0,1,0);scene.add(new T.HemisphereLight(0xffffff,0x647a86,2.5));const light=new T.DirectionalLight(0xffffff,2);light.position.set(4,8,5);scene.add(light);const grid=new T.GridHelper(12,12,0x94b3ab,0xb8ccc3);scene.add(grid);
 const mesh=(geo,color,x,y,z,parent=scene)=>{const m=new T.Mesh(geo,new T.MeshStandardMaterial({color}));m.position.set(x,y,z);parent.add(m);return m};const box=(w,h,d,c,x,y,z,p)=>mesh(new T.BoxGeometry(w,h,d),c,x,y,z,p);const ball=(r,c,x,y,z,p)=>mesh(new T.SphereGeometry(r,16,12),c,x,y,z,p);const cyl=(r,h,c,x,y,z,p)=>mesh(new T.CylinderGeometry(r,r,h,14),c,x,y,z,p);const link=(r,c,p=scene)=>mesh(new T.CylinderGeometry(r,r,1,12),c,0,0,0,p);const setLink=(m,a,b)=>{const av=new T.Vector3(...a),bv=new T.Vector3(...b),v=bv.clone().sub(av);m.position.copy(av.add(bv).multiplyScalar(.5));m.scale.y=v.length();m.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),v.normalize())};
 const slider=(label,min,max,step,value,fn)=>{const l=document.createElement('label');l.innerHTML=`${label} <output>${value}</output><input type="range" min="${min}" max="${max}" step="${step}" value="${value}">`;controls.append(l);const input=l.querySelector('input');input.oninput=()=>{l.querySelector('output').value=input.value;fn(+input.value)};return input};const button=(label,fn)=>{const b=document.createElement('button');b.textContent=label;b.onclick=fn;controls.append(b);return b};let tick=()=>{};
 if(id===4){camera.position.set(13,12,15);camera.lookAt(0,2,0);const blocked=new Set();for(let z=0;z<8;z++)for(let y=0;y<4;y++)if(!(z===4&&y===2))blocked.add(key(3,y,z));for(let z=1;z<9;z++)for(let y=1;y<5;y++)if(z!==6)blocked.add(key(6,y,z));let weight=1,layer=0;const cubes=new Map(),coord=k=>{const [x,y,z]=k.split(',').map(Number);return [x-4,y+.41,z-4]};for(let x=0;x<9;x++)for(let y=0;y<5;y++)for(let z=0;z<9;z++){const k=key(x,y,z),m=box(.82,.82,.82,0xb7c9c4,...coord(k));m.visible=false;cubes.set(k,m)}let result=null;const paint=()=>{for(const [k,m] of cubes){const isStart=k==='0,0,0',isGoal=k==='8,4,8',path=result?.path.includes(k),exp=result?.expanded.has(k),wall=blocked.has(k);m.visible=!!(wall||path||exp||isStart||isGoal);m.material.color.set(isStart?0x218f74:isGoal?0xf1a33e:wall?0x354c53:path?0x45c18c:0x94c7dc);m.material.transparent=!!(exp&&!path&&!wall&&!isStart&&!isGoal);m.material.opacity=m.material.transparent?.22:1;m.material.depthWrite=!m.material.transparent;}for(const b of cells){const k=key(+b.dataset.x,layer,+b.dataset.z);b.classList.toggle('wall',blocked.has(k));b.classList.toggle('path',!!result?.path.includes(k));b.classList.toggle('searched',!!result?.expanded.has(k)&&!result?.path.includes(k));b.textContent=k==='0,0,0'?'S':k==='8,4,8'?'G':'';b.disabled=!!b.textContent;}status.textContent=result?(result.path.length?`Path: ${result.path.length-1} segments · ${result.cost.toFixed(2)} m · Expansions: ${result.count}`:`No path · Expansions: ${result.count}`):'Choose a height layer and edit obstacles, then run search.'};slider('Heuristic weight ε',1,4,.5,1,v=>{weight=v;result=null;paint()});slider('Edit height layer',0,4,1,0,v=>{layer=v;paint()});const cells=[],editor=document.createElement('div');editor.className='voxel-editor';controls.append(editor);for(let z=0;z<9;z++)for(let x=0;x<9;x++){const b=document.createElement('button');b.dataset.x=x;b.dataset.z=z;b.setAttribute('aria-label',`Voxel ${x}, ${z} at selected height`);b.onclick=()=>{const k=key(x,layer,z);blocked.has(k)?blocked.delete(k):blocked.add(k);result=null;paint()};editor.append(b);cells.push(b)}button('Run 3D search',()=>{const t=performance.now();result=plan3D(blocked,weight);paint();status.textContent+=` · ${(performance.now()-t).toFixed(1)} ms`;});button('Clear obstacles',()=>{blocked.clear();result=null;paint()});paint();}
 if(id===3){camera.position.set(0,14,10);camera.lookAt(0,0,0);const rects=[[-5,-5,5,-4.7],[-5,4.7,5,5],[-5,-5,-4.7,5],[4.7,-5,5,5],[-3,-2,-1,0],[1,1,3,3],[1,-3,2.6,-1.8]];for(const [a,b,c,d] of rects)box(c-a,.65,d-b,0x688d89,(a+c)/2,.325,(b+d)/2);let x=0,z=0,angle=0,speed=1,active=true;const sensor=ball(.25,0xefad54,x,.55,z),beam=link(.025,0xf1a33e),points=[];const geo=new T.BufferGeometry(),cloud=new T.Points(geo,new T.PointsMaterial({color:0x258a76,size:.10}));scene.add(cloud);function refresh(){geo.setAttribute('position',new T.Float32BufferAttribute(points.flat(),3));geo.computeBoundingSphere();status.textContent=`Accumulated returns: ${points.length} · Simulated planar ray casting`;}function move(a,b){if(rects.some(([l,t,r,u])=>a>=l-.2&&a<=r+.2&&b>=t-.2&&b<=u+.2))return false;x=a;z=b;sensor.position.set(x,.55,z);return true}slider('Sensor X',-4,4,.1,0,v=>{if(!move(v,z))status.textContent='Sensor position blocked.'});slider('Sensor Z',-4,4,.1,0,v=>{if(!move(x,v))status.textContent='Sensor position blocked.'});slider('Scan speed',.25,3,.25,1,v=>speed=v);const toggle=button('Pause scan',()=>{active=!active;toggle.textContent=active?'Pause scan':'Resume scan'});button('Clear point cloud',()=>{points.length=0;refresh()});let acc=0;tick=dt=>{if(!active)return;acc+=dt*speed;while(acc>.025){acc-=.025;angle+=.055;const dx=Math.cos(angle),dz=Math.sin(angle),r=rayHit(x,z,dx,dz,rects);const hit=[x+dx*r,.55,z+dz*r];setLink(beam,[x,.55,z],hit);points.push(hit);if(points.length>2000)points.shift();refresh()}};refresh();}
 if(id===2){camera.position.set(1,3,8);camera.lookAt(0,1.6,0);box(1,.3,1,0x547c82,0,.15,0);const base=[0,.5,0],a=link(.13,0x5aa5a3),b=link(.11,0xe6ab56),elbow=ball(.19,0x314e56,0,0,0),tip=ball(.13,0x314e56,0,0,0),target=ball(.16,0xe77b65,0,0,0);let x=1.5,y=1.3;function update(){const r=ik(x,y),p=[1.5*Math.cos(r.q1),.5+1.5*Math.sin(r.q1),0],q=[r.tip[0],.5+r.tip[1],0];setLink(a,base,p);setLink(b,p,q);elbow.position.set(...p);tip.position.set(...q);target.position.set(x,.5+y,0);status.textContent=`θ₁ ${(r.q1*180/Math.PI).toFixed(1)}° · θ₂ ${(r.q2*180/Math.PI).toFixed(1)}° · ${r.reachable?'Reachable':'Outside workspace — clamped'}`;}slider('Target X',-3,3,.05,x,v=>{x=v;update()});slider('Target Y above base',0,3,.05,y,v=>{y=v;update()});update();}
 if(id===1){
 camera.position.set(4.8,3.5,5.7);camera.lookAt(0,.8,0);const body=box(1.35,.45,2.2,0xe6a550,0,1.45,0),head=box(.9,.32,.4,0x43656b,0,1.48,1.2);const legs=[[-.65,.85],[-.65,-.85],[.65,.85],[.65,-.85]].map(([x,z])=>({x,z,a:link(.10,0x47656d),b:link(.09,0x8baba7),foot:ball(.13,0x314e56,0,0,0),contact:ball(.18,0x429a80,0,.035,0)}));
 const mode='trot',rate=1.2,stride=.72,duty=.6;tick=dt=>{const phase=((performance.now()/1000)*rate)%1;const g=gait(phase,mode,duty);for(let i=0;i<4;i++){const l=legs[i],p=g[i],hip=[l.x,1.35,l.z],foot=[l.x,.13+p.lift*.42,l.z+p.x*stride],knee=[l.x,.72+p.lift*.18,l.z-.23+p.x*stride*.5];setLink(l.a,hip,knee);setLink(l.b,knee,foot);l.foot.position.set(...foot);l.foot.material.color.set(p.stance?0x429a80:0xe6a550);l.contact.position.set(foot[0],.035,foot[2]);l.contact.visible=p.stance;}};
 }
 if(id===7){
  // Replay chassis + EE from Results/trajectory_best.csv (MR z-up → Three y-up).
  camera.position.set(2.8,2.2,2.6);camera.lookAt(.5,.25,-.4);
  const mr=(x,y,z)=>new T.Vector3(x,z,y); // Modern Robotics (x,y,z) → Three.js
  const cubeSize=.05,pickPad=box(.35,.02,.35,0x6f8f8a,1,.01,0),placePad=box(.35,.02,.35,0x6f8f8a,0,.01,-1);
  const cube=box(cubeSize,cubeSize,cubeSize,0xcb8035,1,cubeSize/2,0);
  const robot=new T.Group();scene.add(robot);
  box(.6,.12,.4,0xe6a550,0,.0963,0,robot);box(.28,.05,.22,0x43656b,.08,.17,0,robot);
  for(const [x,z] of [[-.22,.15],[-.22,-.15],[.22,.15],[.22,-.15]]){const w=cyl(.06,.05,0x314e56,x,.05,z,robot);w.rotation.z=Math.PI/2}
  const armBase=new T.Group();armBase.position.set(.1662,.099,0);robot.add(armBase);
  const armA=link(.035,0x5aa5a3,scene),armB=link(.03,0xe6ab56,scene);
  const ee=new T.Group();scene.add(ee);ball(.035,0x314e56,0,0,0,ee);
  const fingerW=.012,closedGap=cubeSize/2+fingerW/2,openExtra=.03;
  const gripL=box(fingerW,.04,.08,0x24464a,-closedGap,0,.03,ee),gripR=box(fingerW,.04,.08,0x24464a,closedGap,0,.03,ee);
  const lerp=(a,b,u)=>a+(b-a)*u,clamp=(u,a,b)=>Math.max(a,Math.min(b,u));
  const setGap=(open)=>{const g=lerp(closedGap,closedGap+openExtra,open);gripL.position.x=-g;gripR.position.x=g};
  let frames=null,duration=68,pickPos=mr(1,0,cubeSize/2),placePos=mr(0,-1,cubeSize/2),attached=false,prevGrip=0,lastT=0;
  const rotM=new T.Matrix4(),xAxis=new T.Vector3(),yAxis=new T.Vector3(),zAxis=new T.Vector3(),base=new T.Vector3(),mid=new T.Vector3();
  const sample=(t)=>{
   const last=frames.length-1;if(t<=frames[0][0])return frames[0];if(t>=frames[last][0])return frames[last];
   let lo=0,hi=last;while(hi-lo>1){const mid=(lo+hi)>>1;if(frames[mid][0]<=t)lo=mid;else hi=mid}
   const a=frames[lo],b=frames[hi],u=(t-a[0])/Math.max(1e-9,b[0]-a[0]);
   return a.map((v,i)=>i===9?(u<.5?a[9]:b[9]):lerp(v,b[i],u));
  };
  const attachCube=()=>{if(attached)return;ee.updateMatrixWorld(true);ee.attach(cube);cube.position.set(0,0,0);cube.quaternion.identity();attached=true};
  const detachCube=(worldPos)=>{if(!attached){cube.position.copy(worldPos);cube.quaternion.identity();return}scene.attach(cube);cube.position.copy(worldPos);cube.quaternion.identity();attached=false};
  const speed=5; // 68 s → ~13.6 s loop
  tick=()=>{
   if(!frames)return;
   const t=((performance.now()/1000)*speed)%duration;
   if(t<lastT){detachCube(pickPos);prevGrip=0} // new loop
   lastT=t;
   const s=sample(t); // t,phi,x,y,j1..j5,grip,eex,eey,eez,ax,ay,az
   const phi=s[1],x=s[2],y=s[3],grip=s[9];
   robot.position.set(x,0,y);robot.rotation.y=-phi;
   const eePos=mr(s[10],s[11],s[12]);
   zAxis.copy(mr(s[13],s[14],s[15])).normalize();
   xAxis.crossVectors(new T.Vector3(0,1,0),zAxis);if(xAxis.lengthSq()<1e-6)xAxis.set(1,0,0);else xAxis.normalize();
   yAxis.crossVectors(zAxis,xAxis);
   rotM.makeBasis(xAxis,yAxis,zAxis);ee.position.copy(eePos);ee.quaternion.setFromRotationMatrix(rotM);
   robot.updateMatrixWorld(true);armBase.getWorldPosition(base);
   mid.copy(base).lerp(eePos,.45);mid.y+=.08;
   setLink(armA,[base.x,base.y,base.z],[mid.x,mid.y,mid.z]);
   setLink(armB,[mid.x,mid.y,mid.z],[eePos.x,eePos.y,eePos.z]);
   setGap(1-grip);
   if(grip>=.5&&prevGrip<.5)attachCube();
   else if(grip<.5&&prevGrip>=.5)detachCube(placePos);
   else if(grip<.5&&!attached)cube.position.copy(t<22?pickPos:placePos);
   prevGrip=grip;
   void pickPad;void placePad;
  };
  fetch(new URL('./assets/youbot-traj-best.json',import.meta.url)).then(r=>r.json()).then(meta=>{
   if(stopped)return;
   frames=meta.data;duration=meta.duration||frames[frames.length-1][0];
   const cs=meta.cube_size||cubeSize;
   pickPos=mr(meta.cube_start[0],meta.cube_start[1],cs/2);
   placePos=mr(meta.cube_end[0],meta.cube_end[1],cs/2);
   cube.position.copy(pickPos);
  }).catch(err=>console.error('youBot trajectory failed to load',err));
 }

 let raf,last=performance.now();const resize=()=>{const w=Math.max(1,view.clientWidth),h=Math.max(1,view.clientHeight);renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()};const observer=new ResizeObserver(resize);observer.observe(view);resize();let dragging=false,prev=0;if(id!==1&&id!==7){renderer.domElement.onpointerdown=e=>{dragging=true;prev=e.clientX;renderer.domElement.setPointerCapture(e.pointerId)};renderer.domElement.onpointerup=renderer.domElement.onpointercancel=()=>dragging=false;renderer.domElement.onpointermove=e=>{if(!dragging)return;const a=(e.clientX-prev)*.008;prev=e.clientX;const x=camera.position.x,z=camera.position.z;camera.position.x=x*Math.cos(a)-z*Math.sin(a);camera.position.z=x*Math.sin(a)+z*Math.cos(a);camera.lookAt(0,id===4?2:1,0)};}const frame=now=>{if(stopped||!section.isConnected){dispose();return}const dt=Math.min(.05,(now-last)/1000);last=now;tick(dt);renderer.render(scene,camera);raf=requestAnimationFrame(frame)};cleanup=()=>{cancelAnimationFrame(raf);observer.disconnect();scene.traverse(o=>{o.geometry?.dispose();o.material?.dispose()});renderer.dispose();renderer.forceContextLoss();cleanup=()=>{}};raf=requestAnimationFrame(frame);
 }catch(e){console.error(e);view.textContent='3D demo unavailable. Check WebGL and internet connection.';}return dispose;
}
