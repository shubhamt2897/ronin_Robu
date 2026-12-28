
"""Quick check of a walk on flat ground: side roll, foot lift, steps per second and servo load, standing and at 4, 8 and 16 cm/s.

    python tools/check_walk.py v1 learning/learning_v2/pretrained/humanoid_2_uneven.npz

v1 is the older method (plan and corrections). Each run is 20 s with commands 10 ms late. Needs the environment "ronin".
"""
import os
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
files = [f if f == "v1" else str(pathlib.Path(f).resolve()) for f in sys.argv[1:]]
if not files:
    raise SystemExit(__doc__)
sys.argv = ["x", "--robot", "humanoid", "--stage", "rough"]
sys.path.insert(0, str(ROOT / "learning"))
os.chdir(ROOT / "learning")
import mujoco
import numpy as np

import config as C
import methods
from sim import Walker
old,_,_=methods.load('corrected',None); real=mujoco.mj_step
for f in files:
    w=Walker(old,False,C.HANDS,C.SHORT_ARMS); out=[]
    if f!='v1': w.new_policy,w.method=methods.RewardsPolicy(pathlib.Path(f)),'rewards'
    w.delay=.01/C.SIM_DT; T=[]
    def st(m,d): real(m,d); T.append(((d.actuator_force[w.leg]-w.drag*d.actuator_velocity[w.leg])/w.rated).copy())
    mujoco.mj_step=st
    for v in (0,.04,.08,.16):
        w.setup(seed=0); w.reset(); G=[];Z=[];x0=None; T.clear()
        while w.time<20 and not w.fallen:
            w.command(v,0,0); w.step(); a,x,y,z=w.d.qpos[3:7]; G.append(2*(x*z-a*y))
            Z.append([w.d.geom_xpos[k,2]-abs(w.d.geom_xmat[k].reshape(3,3)[2,1])*.075-abs(w.d.geom_xmat[k].reshape(3,3)[2,0])*.038 for k in w.sole])
            if w.time>4 and x0 is None: x0=w.d.qpos[:2].copy(); t0=w.time
        L=np.sqrt((np.array(T)[len(T)//4:]**2).mean(0)).reshape(2,6).max(0); lift=[]
        for c in np.array(Z)[150:].T*1000:
            c=c-np.percentile(c,5); up=c>4; e=np.flatnonzero(np.diff(up.astype(int))); lift+=[c[i:j].max() for i,j in zip(e[:-1],e[1:]) if up[i+1]]
        sp=np.hypot(*(w.d.qpos[:2]-x0))/(w.time-t0)*100 if x0 is not None else 0
        out.append(('FELL ' if w.fallen else '')+(f'standing: load {L.max():.2f}' if v==0 else f'{v*100:.0f} cm/s: got {sp:.1f}, roll {np.degrees(np.std(G[150:]))*2.83:.1f} deg, lift {np.median(lift) if lift else 0:.0f} mm, {len(lift)/17:.1f} steps/s, load hip roll {L[1]:.2f}, busiest {L.max():.2f}'))
    mujoco.mj_step=real; print(pathlib.Path(f).stem if f != 'v1' else 'v1', *out, sep='\n    ', flush=True)
