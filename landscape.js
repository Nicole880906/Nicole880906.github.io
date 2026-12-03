// Procedural island, landscaping and architecture details. No external assets.
export function buildLandscape({T,scene,mesh,box,ball,cyl,rounded,ring,beam,zones}) {
 const grass=0xa8c994, sand=0xe9cfa1, stone=0x9f917d;
 const radius=a=>1+.028*Math.sin(a*3+.3)+.018*Math.cos(a*5-1)+.012*Math.sin(a*9);
 const shape=(scale=1)=>{const sh=new T.Shape();for(let i=0;i<=160;i++){const a=i*Math.PI*2/160,r=radius(a)*scale;const x=29*r*Math.cos(a),z=27*r*Math.sin(a);if(i===0)sh.moveTo(x,z);else sh.lineTo(x,z)}sh.closePath();return sh};
 const layer=(scale,depth,y,color,bevel)=>{const geo=new T.ExtrudeGeometry(shape(scale),{depth,bevelEnabled:true,bevelThickness:bevel,bevelSize:bevel,bevelSegments:2,steps:1,curveSegments:24});geo.rotateX(-Math.PI/2);const m=mesh(geo,color,0,y,0);return m};
 layer(1.02,1.3,-2,stone,.18);layer(1.01,.35,-.85,sand,.16);layer(.965,.28,-.39,grass,.11);
 const walkable=(x,z)=>Math.hypot(x/29,z/27)<.94*radius(Math.atan2(-z/27,x/29));
 const paths=[];
 for(const q of zones){const end=new T.Vector3(q.x,0,q.z),unit=end.clone().normalize(),perp=new T.Vector3(-unit.z,0,unit.x);const start=unit.clone().multiplyScalar(4),finish=end.clone().addScaledVector(unit,-2.7);const curve=new T.CubicBezierCurve3(start,start.clone().lerp(finish,.35).addScaledVector(perp,q.id%2?1.5:-1.5),start.clone().lerp(finish,.75).addScaledVector(perp,q.id%2?1.0:-1.0),finish);paths.push(curve);
  const pts=curve.getPoints(40);function ribbon(width,y,color){const pos=[],idx=[];for(let i=0;i<pts.length;i++){const t=curve.getTangent(i/(pts.length-1));for(const side of [-1,1])pos.push(pts[i].x-t.z*width*.5*side,y,pts[i].z+t.x*width*.5*side);if(i){const k=i*2;idx.push(k-2,k-1,k,k-1,k+1,k)}}const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(pos,3));g.setIndex(idx);g.computeVertexNormals();const m=mesh(g,color,0,0,0);m.material=m.material.clone();m.material.side=T.DoubleSide;m.castShadow=false;}
  ribbon(3.2,.015,0xd5b78b);ribbon(2.92,.027,0xf1dbb7);
  // Small paving joints following the road tangent.
  for(let i=0;i<pts.length;i+=7){const p=pts[i],t=curve.getTangent(i/40);const m=box(2.83,.008,.035,0xdfc6a1,p.x,.034,p.z);m.rotation.y=Math.atan2(t.x,t.z);m.castShadow=false;}
 }
 cyl(5.15,.08,0xc9ae84,0,.01,0);cyl(4.95,.09,0xf8e8cd,0,.035,0);ring(4.65,.035,0xd5b98f,0,.087,0);ring(3.95,.025,0xd5b98f,0,.087,0);
 // Compass inlay and subtle plaza paving.
 for(let i=0;i<8;i++){const a=i*Math.PI/4;const p=box(.07,.009,.85,i%2?0xd6c1a2:0x6b9e96,Math.sin(a)*4.25,.09,Math.cos(a)*4.25);p.rotation.y=a;p.castShadow=false;}
 let seed=901;const rnd=()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/4294967296);
 const roadPts=paths.flatMap(p=>p.getPoints(20));const used=[];
 const clear=(x,z,margin=2)=>walkable(x,z)&&Math.hypot(x,z)>7.8&&!zones.some(q=>Math.hypot(q.x-x,q.z-z)<6.2)&&!roadPts.some(p=>Math.hypot(p.x-x,p.z-z)<margin)&&!used.some(p=>Math.hypot(p.x-x,p.z-z)<2.6)&&!([[-22,-19],[22,19]].some(p=>Math.hypot(p[0]-x,p[1]-z)<2.6));
 for(let i=0;i<95;i++){const x=(rnd()-.5)*53,z=(rnd()-.5)*48;if(!clear(x,z))continue;used.push({x,z});const h=1.1+rnd()*1.15;const g=new T.Group();g.position.set(x,0,z);scene.add(g);cyl(.13,h,0x927558,0,h/2,0,g);if(i%3===0){for(let j=0;j<3;j++)mesh(new T.ConeGeometry(1.0-j*.22,1.1,9),[0x67966f,0x80aa76,0x9abb82][j],0,h*.65+j*.58,0,g)}else{for(let j=0;j<3;j++){const b=mesh(new T.IcosahedronGeometry(.83-j*.10,1),[0x719b72,0x8ab27d,0x9abd8b][j],(j-1)*.36,h+j*.19,(j%2)*.25,g);b.scale.y=1.15;}}
  for(let j=0;j<3;j++){const b=ball(.19,0x80a977,(j-1)*.35,.16,.85,g);b.scale.set(1.2,.7,.8)}
 }
 // Shoreline stones and coastal plants, outside the walkable region.
 for(let i=0;i<38;i++){const a=i*Math.PI*2/38+.035*Math.sin(i),r=radius(a)*.975,x=29*r*Math.cos(a),z=-27*r*Math.sin(a);if(Math.abs(z)<2&&Math.abs(x)>23)continue;const rock=mesh(new T.DodecahedronGeometry(.33+rnd()*.5,0),i%3===0?0xb8b5a0:0xa6a38e,x,-.07,z);rock.scale.set(1.4,.65,1);rock.rotation.y=rnd()*6;}
 // Two landscaped rest areas with benches and flower pots.
 for(const a of [Math.PI/8,Math.PI*9/8]){const g=new T.Group();g.position.set(Math.sin(a)*10,0,Math.cos(a)*10);g.rotation.y=a;scene.add(g);rounded(2.9,.12,2,.15,0xe9d8b9,0,.07,0,g);for(const x of [-.75,.75])box(.12,.38,.45,0x526f70,x,.3,0,g);rounded(1.9,.13,.56,.04,0xb98556,0,.53,0,g);rounded(1.9,.42,.12,.04,0xb98556,0,.84,-.22,g);for(const x of [-1.13,1.13]){cyl(.26,.35,0xd58f6c,x,.3,.65,g);ball(.31,0x739f71,x,.62,.65,g);for(let j=0;j<3;j++)ball(.085,0xffe1a0,x+(j-1)*.13,.81,.65,g)}}
 return {walkable, blocked:(x,z)=>used.some(p=>Math.hypot(p.x-x,p.z-z)<.9)||[Math.PI/8,Math.PI*9/8].some(a=>Math.hypot(Math.sin(a)*10-x,Math.cos(a)*10-z)<1.5)};
}
export function decorateBuildings({T,buildings,zones,box,ball,cyl,rounded,beam,ring,mesh}){
 for(const [i,g] of buildings.entries()){
  const q=zones[i],cream=0xfff3df,dark=0x456367;
  // Distinct entrance bollards and a painted threshold; keep within original collision footprint.
  for(const x of [-1.2,1.2]){cyl(.085,.54,dark,x,.39,2.67,g);cyl(.10,.1,q.color,x,.67,2.67,g)}
  for(let j=0;j<5;j++)box(.17,.018,.16,q.color,(j-2)*.27,.26,2.64,g);
  // Subtle roof seam details, specific to the rectangular buildings.
  if([1,2,6,7].includes(q.id)){
   const y={1:3.78,2:3.71,6:3.15,7:4.65}[q.id];const w=q.id===7?2.55:3.3;
   for(let j=0;j<3;j++)rounded(w,.045,.11,.015,q.id===6?0x8ca5b3:cream,0,y,-.55+j*.45,g);
  }
  if(q.id===1){for(let j=0;j<3;j++)rounded(.25,.5+j*.1,.26,.04,[0x80b1ab,0xe6bc72,0x83989a][j],-1.9+j*.33,.6,-1.65,g);}
  if(q.id===2){for(let j=0;j<3;j++)box(.65,.055,.04,0xc9ebdf,-1.65,1.55+j*.28,2.43,g);}
  if(q.id===3){for(let j=0;j<8;j++){const a=j*Math.PI/4;const p=box(.08,.45,.08,cream,Math.sin(a)*2.28,1.2,Math.cos(a)*2.28,g);p.rotation.y=a;}}
  if(q.id===5){for(let j=0;j<3;j++)ring(.45+j*.21,.018,0xc1c0e3,0,3.19+j*.035,0,g);}
  if(q.id===8){for(let j=0;j<3;j++)ball(.07,[0x9ae1c6,0xeac37c,0x89b5df][j],-.6+j*.2,1.05,1.98,g);}
 }
}
