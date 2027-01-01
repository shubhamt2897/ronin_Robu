"""From moments of an imitation run on to standing, real torque, with the old planner's goal. up_from.py RUN.npz k,k,..."""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np, mpc
z=np.load(sys.argv[1]); H=[]
pl=mpc.Planner(threads=1,samples=110,horizon=1.0,seed=int(sys.argv[3])).prepare()
import mujoco
for q in z['qpos']: pl.d.qpos[:]=q; mujoco.mj_forward(pl.m,pl.d); H.append((pl.d.sensordata[pl.a['torso']][2],pl.d.sensordata[pl.a['up']][2]))
H=np.array(H); o=np.argsort(-(H[:,0]+.03*H[:,1])); pick=[]
for k in o:
    if all(abs(k-j)>15 for j in pick): pick.append(k)
    if len(pick)==6: break
for k in pick[int(sys.argv[2])::2]:
    pl.plan=z['plan'][k].copy(); ok,T,F,A=pl.run(z['qpos'][k],z['qvel'][k],seconds=8)
    print(f'from {k*.05:.1f} s, torso {H[k,0]*100:.0f} cm, upright {H[k,1]:.2f}:','STANDS after %.1f s'%T if ok else 'no',flush=True)
    if ok: np.savez(sys.argv[1].replace('.npz',f'_up{k}.npz'),frames=np.vstack([z['frames'][:k*3],F]),k=k,qpos=np.vstack([z['qpos'][:k],[a[0] for a in A]]),plan=np.concatenate([z['plan'][:k],[a[2] for a in A]]))
