"""From any lying position to the pose from which the learned stand-up starts. hub.py HOW SEED OUT.npz [torque]   HOW: back front random"""
import sys; how,seed,out=sys.argv[1],int(sys.argv[2]),sys.argv[3]; tq=float(sys.argv[4]) if len(sys.argv)>4 else 1.
sys.argv=['follow.py','hub5',str(tq),str(seed),'1',out]; import numpy as np, mujoco, time; src=open('/home/claude/imit/follow.py').read().split("if __name__")[0]; exec(src)
class H(F):
    def cost(self,x,v,q):
        r=self.R[0]; a=self.a; w,X,Y,Z=np.moveaxis(q[...,3:7],-1,0); g=np.stack([2*(X*Z-w*Y),2*(Y*Z+w*X),1-2*(X*X+Y*Y)],-1); h=x[...,a['torso']][...,2]
        far=((g-r[1:4])**2).sum(-1); near=np.exp(-far/.3)                            # first turn the body the right way up, then the limbs
        c=5*far+(6+24*near)*np.abs(h-r[0]).clip(0,.3)+(.08+.42*near)*(self.jw*(q[...,self.jq]-r[6:26])**2).sum(-1).clip(0,12)+.003*(v**2).sum(-1).clip(0,100)
        return c+near*(8*np.abs(x[...,a['posL']][...,2]-r[4])+8*np.abs(x[...,a['posR']][...,2]-r[5])).clip(0,3)
    def library(self,q):
        now=self.d.actuator_length[self.ids]; t=self.R[0][26:]; return [np.repeat(t[None],4,0),np.linspace(now,t,4)]+list(self.lib2[self.rng.permutation(len(self.lib2))[:10]])
pl=H(threads=1,samples=110,horizon=1.0,seed=seed+100).prepare(); lib=pl.lib.copy(); pl.setup(); pl.lib2=lib; pl.lib=lib; pl.lim=pl.m.actuator_forcerange[:,1].copy(); m,d=pl.m,pl.d
q0,v0=mpc.start(pl,how,seed); m.actuator_forcerange[:]*=tq; mujoco.mj_resetData(m,d); d.qpos[:],d.qvel[:]=q0,v0; mujoco.mj_forward(m,d); now=d.actuator_length[pl.ids].copy(); d.ctrl[:]=pl.stand; d.ctrl[pl.ids]=now; pl.plan=np.repeat(now[None],4,0); n=int(pl.every/m.opt.timestep+.5); f=[];A=[]; ok=0; c0=time.time(); best=99; stuck=0
for i in range(int(20/pl.every)):
    P,c=pl.step(d.qpos.copy(),d.qvel.copy()); A.append((d.qpos.copy(),d.qvel.copy(),P)); stuck=0 if c<best-.02 else stuck+1; best=min(best,c)
    pl.bold=min(2.,1+.15*max(0,stuck-12))
    if stuck>45: best=c; stuck=0
    for k in range(n):
        d.ctrl[pl.ids]=[np.interp(k*m.opt.timestep,pl.tk,P[:,j]) for j in range(20)]; mujoco.mj_step(m,d)
        if k%5==0: f.append(d.qpos.copy())
    r=pl.R[0]; g=d.xmat[m.body('pelvis').id].reshape(3,3)[2]; eg=np.linalg.norm(g-r[1:4]); ej=np.sqrt(((d.qpos[pl.jq]-r[6:26])**2).mean()); eh=abs(d.sensordata[pl.a['torso']][2]-r[0]); good=eg<.3 and ej<.22 and eh<.035; ok=ok+1 if good else 0
    if i%40==39: print(f'{(i+1)*.05:.0f} s: lean error {eg:.2f}, joints {ej:.2f} rad, height {eh*100:.0f} cm, cost {c:.1f}',flush=True)
    if ok>=8: break
print(how,seed,f'torque x{tq:g}:','ARRIVES after %.1f s'%((i+1)*.05) if ok>=8 else 'does not arrive','| computing %.0f s'%(time.time()-c0),flush=True)
np.savez(out,frames=np.array(f),ok=ok>=8,qpos=np.array([a[0] for a in A]),qvel=np.array([a[1] for a in A]),plan=np.array([a[2] for a in A]))
