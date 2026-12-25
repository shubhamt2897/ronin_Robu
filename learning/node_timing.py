"""How far apart may the nodes be? Same robot, policy and physics as evaluate.py, only the timing of messages changes.

    python node_timing.py --robot biped --n 15 --out timing_biped.json      # about 5 minutes. Or --robot humanoid
Results: docs/nodes_and_sync.md
"""
import sys, json, os
import numpy as np, mujoco
import config as C
from policy import find_policy
from sim import Walker
from gait import actor_obs, heading, rotate_inv, to_robot
from model import LEG_ACT, ARM_POSE

BASE=5                       # physics steps (10 ms) from sensing to arrival, as in evaluate.py
class Net(Walker):
    """Each target arrives at a node after BASE + late steps, or never. The node then ramps to it within 20 ms."""
    late=(0,0); imu_old=0; arm_late=0; gap=None; loss=0.0; rng=None; arm_amp=1.0
    def start(self):
        self.n=0; st=self.ref.stand
        self.box=[]; self.goal=np.array(st,float).ravel().copy(); self.frm=self.goal.copy(); self.t0=np.full(12,-99); self.seen=np.full(12,-1)
        self.hist=[]; self.armq=[]; self.next_gap=self.rng.exponential(1.0)+2 if self.gap else 1e9; self.dark_until=-1; self.held=None
    def step(self):
        m,d,s,c=self.m,self.d,self.s,self.clock
        x=d.sensordata
        dark=self.time<self.dark_until
        if self.gap and not dark and self.time>=self.next_gap:
            self.dark_until=self.time+self.gap/1000-1e-9; self.next_gap=self.dark_until+self.rng.exponential(1.0)+0.5; dark=True
        ang=np.array([x[s[f"angle_{a}"]][0] for a in LEG_ACT])[None]; vel=np.array([x[s[f"speed_{a}"]][0] for a in LEG_ACT])[None]
        gq=self.ring[max(0,len(self.ring)-1-self.imu_old)] if self.imu_old else (d.qvel[3:6].copy(),d.qpos[3:7].copy())
        now=(ang,vel,gq)
        lost=dark or self.rng.random()<self.loss
        if lost and self.held is not None: now=self.held      # reply lost too: computer works with the last state it has
        self.held=now; ang,vel,gq=now
        obs=actor_obs(to_robot(gq[0][None]),to_robot(rotate_inv(gq[1][None],self.grav)),c,ang-self.zero,vel,self.a1,self.fix,self.ref.stand)
        a=self.policy(obs); c.advance()
        ref,swing,_,_=self.ref(c.cmd,c.phase,c.g)
        self.fix=self.fix+C.ACTION_SMOOTH*(a-self.fix); self.a1=a
        new=(ref+C.ACTION_SCALE*self.fix+self.zero)[0]
        if not dark and not self.rng.random()<self.loss: self.box.append((self.n,len(self.hist),new.copy()))
        self.hist.append(0)
        lift=ARM_POSE["shoulder_lift"]
        self.armq.append(np.array([lift+swing[0]*self.arm_amp,-lift+swing[0]*self.arm_amp][:len(self.arm)]))
        d.ctrl[self.arm]=self.armq[max(0,len(self.armq)-1-self.arm_late)]
        d.xfrc_applied[self.pelvis]=0
        if self.push_left>0:
            r=d.body("pelvis").xmat.reshape(3,3)@(np.array([0,-0.005,0.45 if C.BIPED else 0.55])-m.body_ipos[self.pelvis])
            d.xfrc_applied[self.pelvis,:3]=self.push_force; d.xfrc_applied[self.pelvis,3:]=np.cross(r,self.push_force); self.push_left-=1
        for _ in range(self.nsub):
            for n0,k,tg in self.box:
                for side in (0,1):
                    i=slice(6*side,6*side+6)
                    if self.n==n0+BASE+self.late[side] and k>self.seen[6*side]:
                        u=np.clip((self.n-self.t0[i])/self.nsub,0,1); self.frm[i]=self.frm[i]+(self.goal[i]-self.frm[i])*u
                        self.goal[i]=tg[i]; self.t0[i]=self.n; self.seen[i]=k
            u=np.clip((self.n+1-self.t0)/self.nsub,0,1)
            d.ctrl[self.leg]=self.frm+(self.goal-self.frm)*u
            mujoco.mj_step(m,d); self.n+=1
            self.ring.append((d.qvel[3:6].copy(),d.qpos[3:7].copy())); self.ring=self.ring[-60:]
        self.box=[b for b in self.box if self.n-b[0]<200]
        self.time+=C.CONTROL_DT
        h=heading(d.qpos[None,3:7])[0]; g=to_robot(rotate_inv(d.qpos[None,3:7],self.grav))[0]
        self.tilt=np.degrees(np.arccos(np.clip(-g[2],-1,1))); self.fallen|=bool(self.tilt>np.degrees(C.MAX_TILT))
        return not self.fallen

CONDS=[("baseline",{})]
CONDS+=[(f"right leg late {t} ms",dict(late=(0,t//2))) for t in (10,20,40,60)]
CONDS+=[(f"both legs late {t} ms",dict(late=(t//2,t//2))) for t in (20,40,60,80)]
CONDS+=[(f"IMU old {t} ms",dict(imu_old=t//2)) for t in (10,20,40,60)]
CONDS+=[(f"silence {t} ms",dict(gap=t)) for t in (40,60,100,150,200)]
CONDS+=[(f"loss {p} %",dict(loss=p/100)) for p in (1,5,10,20)]
if not C.BIPED: CONDS+=[(f"arms late {t} ms",dict(arm_late=t//20)) for t in (20,100,200,400)]

if __name__=="__main__":
    n=int(sys.argv[sys.argv.index("--n")+1]); only=sys.argv[sys.argv.index("--only")+1] if "--only" in sys.argv else ""
    w=Net(find_policy()[0]); force=5 if C.BIPED else 10; out=[]
    for name,kw in CONDS:
        if only not in name: continue
        for push in (0,1):
            for seed in range(n):
                w.setup(seed=seed); rng=np.random.default_rng(seed)
                w.zero=np.radians(1)*rng.choice([-1,1],(1,12)); w.reset()
                w.late,w.imu_old,w.arm_late,w.gap,w.loss=(0,0),0,0,None,0.0
                for k,v in kw.items(): setattr(w,k,v)
                w.rng=np.random.default_rng(1000+seed); w.ring=[(w.d.qvel[3:6].copy(),w.d.qpos[3:7].copy())]; w.start()
                x0=w.d.qpos[:2].copy()
                while w.time<12 and not w.fallen:
                    w.command(0.08,0,0)
                    if push and any(abs(w.time-t)<1e-6 for t in (4.0+.16*seed,8.0+.16*seed)): w.push(force,90 if seed%2 else -90)
                    w.step()
                out.append(dict(robot=C.ROBOT,cond=name,push=push,seed=seed,ok=not w.fallen,t=w.time,dist=float(np.linalg.norm(w.d.qpos[:2]-x0))))
    json.dump(out,open(sys.argv[sys.argv.index("--out")+1],"w"))
