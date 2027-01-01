"""Like hub5.py + hub6.py in one, but the grippers are protected: more than LIMIT N on one gripper costs points, so forearms, elbows, knees and hips have to help.
Every pose of the person's movement before the start pose is offered as a try.   hub8.py HOW SEED OUT.npz [torque]"""
import sys; how,seed,out=sys.argv[1],int(sys.argv[2]),sys.argv[3]; tq=float(sys.argv[4]) if len(sys.argv)>4 else 1.
sys.argv=['follow.py','hub64',str(tq),str(seed),'1',out]; import numpy as np, mujoco, time; src=open('/home/claude/imit/follow.py').read().split("if __name__")[0]; exec(src)
LIMIT=15.; LEGS=[0,1,2,3,4,5,10,11,12,13,14,15]
_old=mpc.Planner.with_sensors
def _with(base):                                                                      # adds a force sensor between wrist and gripper
    sn=__import__('side_names'); keep=sn.load
    def patched(*a):
        sp=keep(*a)
        for f in 'lr':
            b=sp.body('hand_'+f); t=b.add_site(); t.name='grip_'+f; x=sp.add_sensor(); x.name,x.type,x.objtype,x.objname='grip'+f,mujoco.mjtSensor.mjSENS_FORCE,mujoco.mjtObj.mjOBJ_SITE,'grip_'+f
        return sp
    sn.load=patched
    try: return _old(base)
    finally: sn.load=keep
mpc.Planner.with_sensors=staticmethod(_with)
class Keep:
    """Remembers every time step, so that a short hit on a gripper is not missed between two samples."""
    def __init__(self,r): self.r=r
    def rollout(self,*a,**k): o=self.r.rollout(*a,**k); self.se=o[1]; return o
class H(F):
    def cost(self,x,v,q):
        r=self.R[0]; a=self.a; w,X,Y,Z=np.moveaxis(q[...,3:7],-1,0); g=np.stack([2*(X*Z-w*Y),2*(Y*Z+w*X),1-2*(X*X+Y*Y)],-1); h=x[...,a['torso']][...,2]
        far=((g-r[1:4])**2).sum(-1); near=np.exp(-far/.3)                            # first turn the body the right way up, then the limbs
        c=5*far+(6+24*near)*np.abs(h-r[0]).clip(0,.3)+(.08+.42*near)*(self.jw*(q[...,self.jq]-r[6:26])**2).sum(-1).clip(0,12)+.003*(v**2).sum(-1).clip(0,100)
        se=np.nan_to_num(self.roll.se,nan=99.); g=np.maximum(np.linalg.norm(se[...,a['gripl']],axis=-1),np.linalg.norm(se[...,a['gripr']],axis=-1)); n=q.shape[1]
        g=np.stack([g[:,i*10:(i+1)*10].max(1) for i in range(n)],1); c=c+.12*(g-LIMIT).clip(0,60)+near*12*((np.abs(q[...,self.jq]-r[6:26])[...,LEGS]-.08).clip(0,1)**2).sum(-1)
        return c+near*(8*np.abs(x[...,a['posL']][...,2]-r[4])+8*np.abs(x[...,a['posR']][...,2]-r[5])).clip(0,3)
    def library(self,q):
        now=self.d.actuator_length[self.ids]; t=self.R[0][26:]; return [np.repeat(t[None],4,0),np.linspace(now,t,4)]+list(self.lib2[self.rng.permutation(len(self.lib2))[:7]])+[self.human[i] for i in self.rng.permutation(len(self.human))[:5]]
pl=H(threads=1,samples=110,horizon=1.0,seed=seed).prepare(); lib=pl.lib.copy(); pl.setup(); pl.lib2=lib; pl.lib=lib; pl.lim=pl.m.actuator_forcerange[:,1].copy(); m,d=pl.m,pl.d; pl.roll=Keep(pl.roll)
z6=np.load('/home/claude/ronin/learning/getup/imitation/safe6.npz'); f6=float(z6['fps']); L6=[]
for t6 in np.arange(0,6.5,.1): d.qpos[:]=z6['Q'][int(t6*f6)]; mujoco.mj_forward(m,d); L6.append(d.actuator_length[pl.ids].copy())
L6=np.array(L6); pl.human=np.array([L6[np.minimum(i+np.array([0,3,7,10]),len(L6)-1)] for i in range(len(L6))]); GR=[]
q0,v0=mpc.start(pl,how,seed); m.actuator_forcerange[:]*=tq; mujoco.mj_resetData(m,d); d.qpos[:],d.qvel[:]=q0,v0; mujoco.mj_forward(m,d); now=d.actuator_length[pl.ids].copy(); d.ctrl[:]=pl.stand; d.ctrl[pl.ids]=now; pl.plan=np.repeat(now[None],4,0); n=int(pl.every/m.opt.timestep+.5); f=[];A=[]; ok=0; c0=time.time(); best=99; stuck=0
for i in range(int(20/pl.every)):
    P,c=pl.step(d.qpos.copy(),d.qvel.copy()); A.append((d.qpos.copy(),d.qvel.copy(),P)); stuck=0 if c<best-.02 else stuck+1; best=min(best,c)
    pl.bold=min(2.,1+.15*max(0,stuck-12))
    if stuck>45: best=c; stuck=0
    for k in range(n):
        d.ctrl[pl.ids]=[np.interp(k*m.opt.timestep,pl.tk,P[:,j]) for j in range(20)]; mujoco.mj_step(m,d); GR.append([np.linalg.norm(d.sensordata[pl.a['grip'+x]]) for x in 'lr'])
        if k%5==0: f.append(d.qpos.copy())
    r=pl.R[0]; g=d.xmat[m.body('pelvis').id].reshape(3,3)[2]; eg=np.linalg.norm(g-r[1:4]); ej=np.sqrt(((d.qpos[pl.jq]-r[6:26])**2).mean()); eh=abs(d.sensordata[pl.a['torso']][2]-r[0]); worst=np.abs(d.qpos[pl.jq]-r[6:26])[LEGS].max(); good=eg<.2 and ej<.12 and worst<.2 and eh<.03; ok=ok+1 if good else 0
    if i%40==39: print(f'{(i+1)*.05:.0f} s: lean error {eg:.2f}, joints {ej:.2f} rad, height {eh*100:.0f} cm, cost {c:.1f}',flush=True)
    if ok>=8: break
print(how,seed,f'torque x{tq:g}:','ARRIVES after %.1f s'%((i+1)*.05) if ok>=8 else 'does not arrive','| gripper load N: 95%% %.0f, highest %.0f'%(np.percentile(np.max(GR,1),95),np.max(GR)),'| computing %.0f s'%(time.time()-c0),flush=True)
np.savez(out,grip=np.array(GR),frames=np.array(f),ok=ok>=8,qpos=np.array([a[0] for a in A]),qvel=np.array([a[1] for a in A]),plan=np.array([a[2] for a in A]))
