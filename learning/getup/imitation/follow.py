"""Imitation test with physics: the planner follows the fitted movement of a person.  follow.py CLIP TORQUE SEED SLOWER OUT.npz [START s]"""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np, mujoco, time, mpc
clip,tq,seed,slow,out=sys.argv[1],float(sys.argv[2]),int(sys.argv[3]),float(sys.argv[4]),sys.argv[5]; t0=float(sys.argv[6]) if len(sys.argv)>6 else 0.
z=np.load(f'/home/claude/imit/{clip}.npz'); Q=z['Q']; fps=float(z['fps'])
class F(mpc.Planner):
    def setup(self):
        m,d=self.m,self.d; self.jq=np.array([m.jnt_qposadr[m.joint(f'{s}_{j}').id] for s in('left','right') for j in('hip_yaw','hip_roll','hip_pitch','knee','ankle_pitch','ankle_roll','shoulder_pan','shoulder_lift','elbow_flex','wrist_flex')])
        self.jw=np.tile([.6,1,1.5,1.5,.5,.5,1,1,.7,.3],2); L=[]
        for q in Q:
            d.qpos[:]=q; mujoco.mj_forward(m,d); s=d.sensordata
            L.append(np.r_[s[self.a['torso']][2],d.xmat[m.body('pelvis').id].reshape(3,3)[2],s[self.a['posL']][2],s[self.a['posR']][2],q[self.jq],d.actuator_length[self.ids]])
        self.R=np.array(L); self.T=(len(Q)-1)/fps; self.ph=t0; self.lib=np.zeros((0,4,20)); return self
    def ref(self,t):
        k=np.clip(t,0,self.T)*fps; i=np.minimum(k.astype(int),len(Q)-2); f=(k-i)[...,None]; return self.R[i]*(1-f)+self.R[i+1]*f
    def cost(self,x,v,q):
        t=self.ph+np.arange(4,self.n,10)*self.m.opt.timestep/slow; r=self.ref(t); a=self.a
        w,X,Y,Z=np.moveaxis(q[...,3:7],-1,0); g=np.stack([2*(X*Z-w*Y),2*(Y*Z+w*X),1-2*(X*X+Y*Y)],-1)
        h=x[...,a['torso']][...,2]
        c=30*np.abs(h-r[:,0]).clip(0,.3)+4*((g-r[:,1:4])**2).sum(-1)+.5*(self.jw*(q[...,self.jq]-r[:,6:26])**2).sum(-1).clip(0,8)
        c+=8*np.abs(x[...,a['posL']][...,2]-r[:,4]).clip(0,.2)+8*np.abs(x[...,a['posR']][...,2]-r[:,5]).clip(0,.2)+.004*(v**2).sum(-1).clip(0,100)
        e=((t-self.T+.8)/.8).clip(0,1); return c+e*super().cost(x,v,q)
    def library(self,q):
        L=[]
        for lead in(0,.1,.25,.5,.8): L.append(self.ref(self.ph+(self.tk+lead)/slow)[:,26:])
        return L
    def follow(self,qpos,qvel,seconds):
        m,d=self.m,self.d; mujoco.mj_resetData(m,d); d.qpos[:],d.qvel[:]=qpos,qvel; d.ctrl[:]=self.stand; d.ctrl[self.ids]=self.ref(np.array([self.ph]))[0,26:]
        n=int(self.every/m.opt.timestep+.5); f=[];A=[];U=[];PH=[];still=0; wait=0; self.plan=self.ref(self.ph+self.tk/slow)[:,26:]
        for i in range(int(seconds/self.every)):
            P,c=self.step(d.qpos.copy(),d.qvel.copy()); A.append((d.qpos.copy(),d.qvel.copy(),P))
            for k in range(n):
                d.ctrl[self.ids]=[np.interp(k*m.opt.timestep,self.tk,P[:,j]) for j in range(20)]; mujoco.mj_step(m,d); U.append(np.abs(d.actuator_force)/self.lim)
                if k%5==0:f.append(d.qpos.copy())
            r=self.ref(np.array([self.ph]))[0]; h,u=d.sensordata[self.a['torso']][2],d.sensordata[self.a['up']][2]; g=d.xmat[m.body('pelvis').id].reshape(3,3)[2]
            if abs(h-r[0])<.045 and np.linalg.norm(g-r[1:4])<.45: self.ph=min(self.T,self.ph+self.every/slow)
            PH.append(self.ph); wait=wait+1 if len(PH)>1 and PH[-1]-PH[-2]<.8*self.every/slow else 0
            if wait>24 and self.ph<self.T: self.ph=min(self.T,self.ph+.4*self.every)     # stuck for 1.2 s: the person moves on slowly
            still=still+1 if h>.93*mpc.STAND_H and u>.96 else 0
            if i%20==19: print(f'{(i+1)*self.every:.0f} s: movement at {self.ph:.1f} of {self.T:.1f} s, torso {h*100:.0f} cm (person {r[0]*100:.0f}), upright {u:.2f}, cost {c:.2f}',flush=True)
            if still*self.every>=2: break
        return still*self.every>=2,(i+1)*self.every,np.array(f),A,np.array(U),np.array(PH)
if __name__=='__main__':
    pl=F(threads=1,samples=110,horizon=.8,seed=seed).prepare(); pl.setup(); pl.lim=pl.m.actuator_forcerange[:,1].copy(); pl.m.actuator_forcerange[:]*=tq
    q=Q[int(t0*fps)].copy(); q[2]+=.004; c=time.time(); ok,T,f,A,U,PH=pl.follow(q,np.zeros(pl.m.nv),(pl.T-t0)*slow*1.6+5)
    print(clip,f'torque x{tq:g} seed {seed} slower x{slow:g}:','STANDS after %.1f s'%T if ok else 'does not stand','| reached %.1f of %.1f s'%(PH.max(),pl.T),'| computing %.0f s'%(time.time()-c),'| mean share of servo torque %.2f'%U.mean(),flush=True)
    np.savez(out,frames=f,ok=ok,qpos=np.array([a[0] for a in A]),qvel=np.array([a[1] for a in A]),plan=np.array([a[2] for a in A]),load=U,ph=PH)
