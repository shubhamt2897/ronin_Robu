import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup/imitation/training')
import numpy as np,torch,task,mujoco,imitate as train
torch.set_num_threads(1); s=torch.load(sys.argv[1],weights_only=False); e=task.GetUp(1,1,1.0,7); pi=train.Net(e.obs()[0].shape[1],20); pi.load_state_dict(s['pi']); m=e.m; d=mujoco.MjData(m); W=m.body_subtreemass[0]*9.81; fl=m.geom('floor').id
part=lambda b: next((p for k,p in (('hand','gripper'),('wrist','wrist'),('forearm','forearm'),('upper_arm','upper arm'),('foot','foot'),('shin','shin'),('thigh','thigh'),('head','head'),('pelvis','torso')) if b.startswith(k)),b)
P=['gripper','wrist','forearm','upper arm','torso','head','thigh','shin','foot']; f6=np.zeros(6)
def forces(q,v,c):
    d.qpos[:],d.qvel[:],d.ctrl[:]=q,v,e.stand; d.ctrl[e.ids]=c; mujoco.mj_forward(m,d); F=dict.fromkeys(P,0.); one=0.
    H={}
    for i in range(d.ncon):
        g=d.contact[i].geom
        if fl in g:
            b=m.body(m.geom_bodyid[g[0] if g[1]==fl else g[1]]).name; mujoco.mj_contactForce(m,d,i,f6); F[part(b)]+=f6[0]
            if b.startswith('hand'): H[b]=H.get(b,0)+f6[0]
    return np.array([F[p] for p in P]),max(H.values(),default=0.),np.abs(d.actuator_force[e.ids])/e.lim
A1=[];A2=[]
for r in sys.argv[2:]:
    z=np.load(r); X=[forces(q,v,p[0]) for q,v,p in zip(z['qpos'],z['qvel'],z['plan'])]; a=np.array([x[0] for x in X]); h=np.array([x[1] for x in X])
    e.eval_start=5.1; e.reset(np.arange(1)); q,v=z['frames'][-1],z['qvel'][-1]; e.qpos[:]=q; e.qvel[:]=v; D=e.datas[0]; D.qpos[:]=q; D.qvel[:]=v; D.ctrl[:]=e.stand; mujoco.mj_forward(m,D); e.sens[:]=D.sensordata; e.age[:]=-1.
    Y=[]; won=False
    for t in range(int((e.T-5.1+task.HOLD)/task.DT)+2):
        with torch.no_grad(): u=pi(torch.from_numpy(e.obs()[0])).numpy()
        ql,vl,cl=None,None,None; _,i=e.step(u.astype(float))
        if i['done'].any(): won=bool(i['won'][0]); break
        Y.append(forces(e.qpos[0],e.qvel[0],e.rC[e.k()[0]]+task.SCALE*e.low[0]))
    b=np.array([y[0] for y in Y]); h2=np.array([y[1] for y in Y]); L=np.array([y[2] for y in Y]); n=min(len(b),int(8/.02))
    A1.append(a.mean(0)/W); A2.append(b[:n].mean(0)/W)
    print(r.split('/')[-1],'stands' if won else 'falls','| planner: one gripper 95%%/max %.0f / %.0f N | trained: 95%%/max %.0f / %.0f N'%(np.percentile(h,95),h.max(),np.percentile(h2,95),h2.max()),flush=True)
print('body weight %.1f N'%W)
for p,x,y in zip(P,np.mean(A1,0),np.mean(A2,0)): print(f'{p:10s} planner part {100*x:5.1f} % of the weight | trained part, first 8 s {100*y:5.1f} %')
