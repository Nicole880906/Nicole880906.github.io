import {revisions} from './robotics/sources.mjs';
import {icp,identity2,transform2} from './robotics/registration.mjs';
import {reference,pControl,carNextState,stageCost} from './robotics/control.mjs';
import {stateToTwe,nextState,jointPositions} from './robotics/youbot.mjs';
import {resamplePath} from './robotics/path.mjs';
const repo='https://github.com/Nicole880906/';
const descriptions={
  2:['youBot kinematics bench','youBot_Pick_and_Place','StateToTwe.m + NextState.m','Five-joint body-screw forward kinematics and four-wheel chassis odometry from my MATLAB project. This bench is separate from the surgical robot; it does not simulate dVRK or run the full pick-and-place feedback controller.'],
  3:['ICP scan registration','LiDAR-based-SLAM','code/icp.py','Align two synthetic planar scans with my iterative closest point algorithm. Nearest-neighbor association, proper Kabsch alignment and transform composition run locally. This is scan registration, one component of SLAM; it does not run pose-graph optimization.'],
  7:['Trajectory tracking bench','MPC_and_PI_Control_for_Trajectory_Tracking','code/p_controller.py','My P controller, reference trajectories and exact noiseless unicycle dynamics run in the browser. The displayed stage cost comes from mpc.py. This bench does not run CasADi/IPOPT MPC or generalized policy iteration.'],
  5:['Path sampling bench','Conditional-Diffusion-for-Robot-Path-Planning','scripts/planner.py','Arc-length trajectory resampling from my diffusion planner’s postprocessing code. Click the floor to add waypoints. This runs the resampling algorithm; it does not run the trained U-Net or diffusion inference.']
};
export async function mountRepositoryLab(root,id){
  if(!descriptions[id])return ()=>{};
  const [title,project,file,description]=descriptions[id],section=document.createElement('section');section.className='playground repo-lab';
  section.innerHTML=`<span class="eyebrow">FROM MY REPOSITORY / BROWSER COMPUTATION</span><h3>${title}</h3><p class="demo-note">${description}</p><a class="ex-link" target="_blank" rel="noopener noreferrer" href="${repo+project}/blob/${revisions[project]}/${file}">GitHub ↗</a><div class="demo-view"></div><div class="demo-controls"></div><p class="demo-status" aria-live="polite"></p><p class="lab-legend"></p>`;root.append(section);
  const view=section.querySelector('.demo-view'),controls=section.querySelector('.demo-controls'),status=section.querySelector('.demo-status'),legend=section.querySelector('.lab-legend');
  let stopped=false,worker=null,raf=0,observer=null,renderer=null,scene=null,request=0;
  const dispose=()=>{if(stopped)return;stopped=true;worker?.terminate();cancelAnimationFrame(raf);observer?.disconnect();scene?.traverse(o=>{o.geometry?.dispose();if(Array.isArray(o.material))o.material.forEach(m=>m.dispose());else o.material?.dispose()});renderer?.dispose();renderer?.forceContextLoss();};
  const slider=(label,min,max,step,value,oninput)=>{const l=document.createElement('label');l.append(document.createTextNode(label+' '));const out=document.createElement('output');out.value=value;const el=document.createElement('input');Object.assign(el,{type:'range',min,max,step,value});l.append(out,el);controls.append(l);el.oninput=()=>{out.value=el.value;oninput(+el.value)};return el;};
  const button=(label,fn)=>{const b=document.createElement('button');b.textContent=label;b.onclick=fn;controls.append(b);return b;};
  const select=(label,values,fn)=>{const l=document.createElement('label');l.textContent=label+' ';const s=document.createElement('select');for(const v of values)s.add(new Option(v,v));s.onchange=()=>fn(s.value);l.append(s);controls.append(l);return s;};
  try{
    const T=await import('three');if(stopped||!section.isConnected){dispose();return dispose;}
    scene=new T.Scene();scene.background=new T.Color(0xe6eee6);renderer=new T.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,1.5));view.append(renderer.domElement);
    const camera=new T.PerspectiveCamera(42,1,.01,100);camera.position.set(7,8,9);camera.lookAt(0,0,0);scene.add(new T.HemisphereLight(0xffffff,0x627a81,2.5));const light=new T.DirectionalLight(0xffffff,2);light.position.set(3,7,4);scene.add(light);scene.add(new T.GridHelper(10,20,0x8aaca4,0xc3d4cb));
    const material=color=>new T.MeshStandardMaterial({color});
    const ball=(r,color)=>{const m=new T.Mesh(new T.SphereGeometry(r,16,12),material(color));scene.add(m);return m;};
    const box=(w,h,d,color)=>{const m=new T.Mesh(new T.BoxGeometry(w,h,d),material(color));scene.add(m);return m;};
    const pointSet=(color,size=.07)=>{const geometry=new T.BufferGeometry(),m=new T.Points(geometry,new T.PointsMaterial({color,size}));scene.add(m);return p=>{geometry.setAttribute('position',new T.Float32BufferAttribute(p.flat(),3));geometry.computeBoundingSphere();};};
    const line=(color)=>{const geometry=new T.BufferGeometry(),m=new T.Line(geometry,new T.LineBasicMaterial({color}));scene.add(m);return p=>{geometry.setAttribute('position',new T.Float32BufferAttribute(p.flat(),3));geometry.computeBoundingSphere();};};
    const planar=(p,y=.04)=>p.map(([x,z])=>[x,y,z]);let tick=()=>{};
    if(id===3){
      camera.position.set(0,10,6);camera.lookAt(0,0,0);
      const target=[];for(let i=0;i<120;i++){const a=i/120*2*Math.PI,r=2+.45*Math.cos(3*a)+.2*Math.sin(5*a);target.push([r*Math.cos(a),r*Math.sin(a)]);}
      const drawTarget=pointSet(0x358d79),drawRaw=pointSet(0xe2a34c),drawAligned=pointSet(0x6555b5),drawHistory=line(0x6555b5);
      let x=.35,z=-.25,angle=.12,iterations=50,source=[];drawTarget(planar(target));
      const update=()=>{request++;worker?.terminate();worker=null;run.disabled=false;const c=Math.cos(angle),s=Math.sin(angle);source=transform2(target,[[c,-s,x],[s,c,z],[0,0,1]]);drawRaw(planar(source,.06));drawAligned([]);drawHistory([]);status.textContent='Synthetic scan offset changed. Run ICP to estimate its alignment.';};
      slider('Scan translation X (m)',-.8,.8,.05,x,v=>{x=v;update()});slider('Scan translation Y (m)',-.8,.8,.05,z,v=>{z=v;update()});slider('Scan rotation (degrees)',-30,30,1,Math.round(angle*180/Math.PI),v=>{angle=v*Math.PI/180;update()});slider('Iteration budget',1,80,1,iterations,v=>{iterations=v;update()});
      const finish=(result,started)=>{drawAligned(planar(result.points,.09));const t=result.T;const trajectory=result.history.map((v,i)=>[-3+i*.065,.12+v,3]);drawHistory(trajectory);status.textContent=`${result.iterations} updates · mean residual ${result.residual.toExponential(2)} m · estimated translation (${t[0][2].toFixed(3)}, ${t[1][2].toFixed(3)}) m · rotation ${(Math.atan2(t[1][0],t[0][0])*180/Math.PI).toFixed(2)}° · ${(performance.now()-started).toFixed(1)} ms (includes worker startup)`;run.disabled=false;};
      const run=button('Run ICP',()=>{const token=++request,started=performance.now();run.disabled=true;status.textContent='Aligning scans…';
        const fallback=()=>{worker?.terminate();worker=null;if(!stopped&&token===request){try{finish(icp(source,target,identity2(),iterations),started)}catch(e){status.textContent=e.message;run.disabled=false;}}};
        try{worker?.terminate();worker=new Worker(new URL('./robotics/worker.mjs',import.meta.url),{type:'module'});worker.onmessage=({data})=>{if(stopped||data.token!==request)return;if(data.error){status.textContent=data.error;run.disabled=false;}else finish(data.result,started);worker?.terminate();worker=null;};worker.onerror=e=>{e.preventDefault();fallback()};worker.postMessage({token,source,target,iterations});}catch{fallback();}
      });
      button('Reset scan',()=>{x=.35;z=-.25;angle=.12;iterations=50;[...controls.querySelectorAll('input')].forEach((el,i)=>{el.value=[x,z,7,iterations][i];el.previousElementSibling.value=el.value});angle=7*Math.PI/180;update();});
      legend.textContent='Green: reference scan · Amber: displaced scan · Purple: registered scan · Purple curve: mean nearest-neighbor error by iteration (vertical height). ICP is local and can converge to the wrong match for large offsets.';update();
    }
    if(id===4){
      camera.position.set(0,8,7);camera.lookAt(0,0,0);const car=box(.4,.2,.24,0x375d67),target=ball(.10,0xe3aa48),drawReference=line(0x7ba79c),drawActual=line(0x6655a2);
      let name='circle',kv=.55,kw=1,k=0,state=[],history=[],active=false,elapsed=0,totalError=0;
      const refresh=()=>{const ref=reference(k,name);car.position.set(state[0],.15,state[1]);car.rotation.y=-state[2];target.position.set(ref[0],.14,ref[1]);drawActual(planar(history,.10));};
      const reset=()=>{k=0;state=reference(2,name);history=[state.slice(0,2)];elapsed=0;totalError=0;drawReference(planar(Array.from({length:101},(_,i)=>reference(i,name))));refresh();status.textContent='Ready · simulation Δt = 0.5 s · source velocity limits v ∈ [0.1, 1], ω ∈ [−1, 1].';};
      select('Reference path',['circle','ellipse','rounded_rectangle','lissajous'],v=>{name=v;reset()});slider('Position gain kᵥ',.1,2,.05,kv,v=>kv=v);slider('Heading gain kω',.1,3,.1,kw,v=>kw=v);
      const step=()=>{const ref=reference(k,name),u=pControl(state,ref,kv,kw),cost=stageCost(state,ref,u);state=carNextState(state,u);k++;const error=Math.hypot(state[0]-reference(k,name)[0],state[1]-reference(k,name)[1]);totalError+=error;history.push(state.slice(0,2));if(history.length>600)history.shift();refresh();status.textContent=`Step ${k} · error ${error.toFixed(3)} m · mean ${ (totalError/k).toFixed(3)} m · v ${u[0].toFixed(3)} m/s · ω ${u[1].toFixed(3)} rad/s · MPC stage cost ${cost.toFixed(2)} (diagnostic only)`;};
      const play=button('Run tracking',()=>{active=!active;play.textContent=active?'Pause tracking':'Run tracking'});button('Single step',()=>{active=false;play.textContent='Run tracking';step()});button('Reset tracking',()=>{active=false;play.textContent='Run tracking';reset()});tick=dt=>{if(!active)return;elapsed+=dt;while(elapsed>=.15){elapsed-=.15;step()}};legend.textContent='Green: reference · Purple: actual trajectory · Amber: target · Simulation playback is accelerated. The source P controller follows reference heading; large tracking errors are visible rather than hidden.';reset();
    }
    if(id===2){
      camera.position.set(1.6,1.4,1.8);camera.lookAt(0,.3,0);let state=[0,0,0,0,0,0,0,0,0,0,0,0],active=false,wheels=[0,0,0,0];
      const chassis=box(.47,.19,.30,0x38616a),tip=ball(.035,0xf0ad4d),joints=Array.from({length:7},()=>ball(.025,0x38616a)),arm=line(0xb36f36),trail=line(0x65a79e);const history=[];
      const render=()=>{const points=jointPositions(state),p=points.map(([x,y,z])=>[x,z,-y]);joints.forEach((m,i)=>m.position.set(...p[i]));arm(p);chassis.position.set(state[1],.0963,-state[2]);chassis.rotation.y=state[0];tip.position.set(...p.at(-1));const T=stateToTwe(state);status.textContent=`End effector: (${T[0][3].toFixed(4)}, ${T[1][3].toFixed(4)}, ${T[2][3].toFixed(4)}) m · chassis heading ${(state[0]*180/Math.PI).toFixed(1)}° · x forward, y left, z up`;};
      const jointInputs=[];for(let i=0;i<5;i++)jointInputs.push(slider(`Joint ${i+1} (rad)`,-2.8,2.8,.02,0,v=>{state[i+3]=v;render()}));
      select('Wheel motion',['forward','sideways','rotate'],v=>{mode=v;setWheels()});let mode='forward',speed=4;const setWheels=()=>{wheels=(mode==='forward'?[1,1,1,1]:mode==='sideways'?[-1,1,-1,1]:[-1,1,1,-1]).map(v=>v*speed)};
      slider('Wheel speed (rad/s)',-8,8,.5,speed,v=>{speed=v;setWheels()});setWheels();const play=button('Run wheel odometry',()=>{active=!active;play.textContent=active?'Pause odometry':'Run wheel odometry'});button('Reset youBot',()=>{active=false;play.textContent='Run wheel odometry';state=Array(12).fill(0);history.length=0;trail([]);jointInputs.forEach(el=>{el.value=0;el.previousElementSibling.value='0'});render()});
      tick=dt=>{if(!active)return;state=nextState(state,[...wheels,0,0,0,0,0],dt);history.push([state[1],.02,-state[2]]);if(history.length>400)history.shift();trail(history);render();};legend.textContent='Amber: tool position · Brown: joint-center chain (schematic links) · Green: chassis trail. Robot dimensions and screw axes come from the project. No collision checking or grasping simulation.';render();
    }
    if(id===5){
      camera.position.set(0,9,7);camera.lookAt(0,0,0);let path=[[-3,-2],[-2,1],[-.5,1],[1,-1],[3,2]],n=64;const drawPath=line(0x557e86),drawSamples=pointSet(0xe4a64c,.09),drawWaypoints=pointSet(0x6755a5,.14);
      const update=()=>{const samples=resamplePath(path,n);drawPath(planar(path));drawWaypoints(planar(path,.06));drawSamples(planar(samples,.09));const length=path.slice(1).reduce((s,p,i)=>s+Math.hypot(p[0]-path[i][0],p[1]-path[i][1]),0);status.textContent=`${path.length} waypoints → ${samples.length} arc-length samples · polyline length ${length.toFixed(3)} m · target spacing ${(length/(n-1)).toFixed(3)} m`;};
      slider('Output samples',16,128,8,n,v=>{n=v;update()});button('Reset path',()=>{path=[[-3,-2],[-2,1],[-.5,1],[1,-1],[3,2]];update()});button('Undo waypoint',()=>{if(path.length>1){path.pop();update()}});
      const ray=new T.Raycaster(),plane=new T.Plane(new T.Vector3(0,1,0),0),v=new T.Vector3();let down=null;
      renderer.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY]});renderer.domElement.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;down=null;const r=renderer.domElement.getBoundingClientRect();ray.setFromCamera(new T.Vector2((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1),camera);if(ray.ray.intersectPlane(plane,v)&&Math.abs(v.x)<=5&&Math.abs(v.z)<=5&&path.length<128){path.push([v.x,v.z]);update();}});
      legend.textContent='Purple: input waypoints · Amber: uniformly spaced samples along the polyline · No learned trajectory is generated. Duplicate and single-point paths are supported.';update();
    }
    observer=new ResizeObserver(()=>{const w=Math.max(1,view.clientWidth),h=Math.max(1,view.clientHeight);renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()});observer.observe(view);
    let last=performance.now();const frame=now=>{if(stopped||!section.isConnected){dispose();return;}tick(Math.min(.05,(now-last)/1000));last=now;renderer.render(scene,camera);raf=requestAnimationFrame(frame)};raf=requestAnimationFrame(frame);
  }catch(e){status.textContent=`Repository lab unavailable: ${e.message}`;dispose();}
  return dispose;
}
