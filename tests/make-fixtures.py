"""Regenerate cross-language fixtures using bundled original code + NumPy/SciPy.
Run from repository root: python3 tests/make-fixtures.py
"""
import sys, types, importlib.util, json, pathlib, numpy as np
from scipy.linalg import expm
root=pathlib.Path(__file__).resolve().parents[1]
src=root/'reference-source'
def load(name,path):
 spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
# Import the unchanged P controller and trajectories, supplying only utils constants.
u=types.ModuleType('utils');u.v_min=.1;u.v_max=1;u.w_min=-1;u.w_max=1;u.T=100;u.time_step=.5;sys.modules['utils']=u
p=load('p_controller',src/'MPC_and_PI_Control_for_Trajectory_Tracking/code/p_controller.py').PController()
tr=load('trajectories',src/'MPC_and_PI_Control_for_Trajectory_Tracking/code/trajectories.py')
controls=[]
for name in ['circle','ellipse','rounded_rectangle','lissajous']:
 for k in [0,2,17,51,100]:
  ref=np.array(getattr(tr,name)(k));state=np.array([.7,-.8,3.0]);control=p(k,state,ref);v,w=control;dt=.5;a=w*dt/2;sinc=1-a*a/6 if abs(a)<1e-6 else np.sin(a)/a
  nxt=[state[0]+dt*sinc*np.cos(state[2]+a)*v,state[1]+dt*sinc*np.sin(state[2]+a)*v,state[2]+dt*w]
  controls.append(dict(name=name,k=k,ref=ref.tolist(),state=state.tolist(),control=control.tolist(),next=nxt))
ic=load('icp',src/'LiDAR-based-SLAM/code/icp.py')
cloud=np.array([[np.cos(a)*(2+.3*np.cos(3*a)),np.sin(a)*(2+.3*np.cos(3*a))] for a in np.linspace(0,2*np.pi,61)[:-1]])
a=.07;R=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]);source=cloud@R.T+np.array([.2,-.15]);T,err=ic.icp(source,cloud,np.eye(3))
z=np.array([[-2,0],[1,1],[2,-1],[0,2]],dtype=float);m=z@R.T+np.array([.3,.7]);kr,kp=ic.kabsch_2D(z,m)
# Independent homogeneous matrix exponential evaluates the MATLAB FKinBody call.
B=np.array([[0,0,1,0,.033,0],[0,-1,0,-.5076,0,0],[0,-1,0,-.3526,0,0],[0,-1,0,-.2176,0,0],[0,0,1,0,0,0]])
fk=[]
for joints in [[0]*5,[.3,-.4,.8,-.6,.1],[-1,.5,-.7,.3,1.4]]:
 state=[.25,.3,-.2]+joints+[0]*4;arm=np.eye(4);arm[:3,3]=[.033,0,.6546]
 for b,t in zip(B,joints):
  wx,wy,wz=b[:3];se=np.array([[0,-wz,wy,b[3]],[wz,0,-wx,b[4]],[-wy,wx,0,b[5]],[0,0,0,0]]);arm=arm@expm(se*t)
 phi,x,y=state[:3];base=np.array([[np.cos(phi),-np.sin(phi),0,x],[np.sin(phi),np.cos(phi),0,y],[0,0,1,.0963],[0,0,0,1]]);mount=np.eye(4);mount[:3,3]=[.1662,0,.0026]
 fk.append(dict(state=state,T=(base@mount@arm).tolist()))
# A small pqdict-compatible queue substitutes only the Python dependency.
# The original AStar/Environment implementations are otherwise imported unchanged.
class PQ(dict):
 def popitem(self):
  k=min(self,key=self.get);v=self[k];del self[k];return k,v
pq=types.ModuleType('pqdict');pq.pqdict=PQ;sys.modules['pqdict']=pq
sys.path.insert(0,str(src/'Weighted_Astar_Dynamic_3D_Maps/code'))
astar=load('astar',src/'Weighted_Astar_Dynamic_3D_Maps/code/astar.py');envmod=load('environment',src/'Weighted_Astar_Dynamic_3D_Maps/code/environment.py')
planning=[]
for blocks in [[],[[.6,-.2,-.2,.9,1.3,1.3]],[[.6,-.2,-.2,.9,2.2,2.2]]]:
 start=[0,0,0];goal=[2,2,2];boundary=[0,0,0,2,2,2];env=envmod.Environment(np.array([boundary]),np.array(blocks),np.array(goal));path,count=astar.AStar(1).search(start,env)
 planning.append(dict(start=start,goal=goal,boundary=boundary,blocks=blocks,cost=None if path is None else float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()),count=count))
result=dict(controls=controls,icp=dict(source=source.tolist(),target=cloud.tolist(),T=T.tolist(),error=err),kabsch=dict(source=z.tolist(),target=m.tolist(),T=[[*kr[0],kp[0]],[*kr[1],kp[1]],[0,0,1]]),fk=fk,planning=planning)
(root/'tests/fixtures.json').write_text(json.dumps(result,indent=2));print('Generated fixtures from original Python and independent MATLAB formula evaluation.')
