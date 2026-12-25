"""Load of the leg servos when the hip pitch axis is moved. Plans the walk again for each layout, then simulates it.

    python tools/hip_test.py <mm back> <mm up> <lean, rad> [<mm wider each side>]     # layout A: 43 -8 0
    python tools/hip_test.py 0 0 0.07                                                # v0.11 as it is
"""
import os, re, sys, tempfile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(os.path.join(ROOT, "learning")); sys.path.insert(0, ".")
import numpy as np, mujoco, pathlib, io, contextlib
import config as C
dy,dz,lean=float(sys.argv[1]),float(sys.argv[2]),float(sys.argv[3])
dx=float(sys.argv[4]) if len(sys.argv)>4 else 0.0
src=C.robot_file('jaw',False); s=src.read_text()
n=0
def f(m):
    global n; n+=1; return f'{m[1]}pos="{m[2]} {float(m[3])+dy/1000:.6g} {float(m[4])+dz/1000:.6g}"'
s=re.sub(r'(<body name="thigh_[rl]" )pos="(\S+) (\S+) (\S+)"',f,s)
# keep leg reaching the floor when the axis moves up: longer thigh
s=re.sub(r'(<body name="shin_[rl]" )pos="(\S+) (\S+) (\S+)"',lambda m:f'{m[1]}pos="{m[2]} {m[3]} {float(m[4])-dz/1000:.6g}"',s)
assert n==2
s=re.sub(r'(<body name="yaw_([rl])" )pos="(\S+) ',lambda m:f'{m[1]}pos="{float(m[3])+(dx if m[2]=="r" else -dx)/1000:.6g} ',s)
p=src.with_name(f'tmp_{int(dy)}_{int(dz)}_{int(lean*100)}_{int(dx)}_scene.xml'); p.write_text(s)
C.robot_file=lambda *a,**k:p; C.LEAN=lean; C.REFERENCE=pathlib.Path(tempfile.gettempdir(),f'ref_{int(dy)}_{int(dz)}_{int(lean*100)}_{int(dx)}.npz')
import make_reference as M; M.STYLE['lean']=lean
with contextlib.redirect_stdout(io.StringIO()) as o: M.main()
import gait, sim; from policy import *
gait.Reference.__init__.__defaults__=(C.REFERENCE,)
from sim import Walker,LEG_ACT,LEG_JOINTS
w=Walker(NumpyPolicy('pretrained/ronin_v0.11_walk.npz'),False,'jaw',False); m,d=w.m,w.d; w.reset()
hip=d.joint('right_hip_pitch').xanchor.copy(); ank=d.joint('right_ankle_pitch').xanchor; 
ids=[b for b in range(m.nbody) if b and not any(k in m.body(b).name for k in('thigh_r','shin_r','cross_r','foot_r'))]
M_=m.body_mass[ids]; c=(M_[:,None]*d.xipos[ids]).sum(0)/M_.sum()
print(f'## axis back {dy:.0f} up {dz:.0f} lean {np.degrees(lean):.0f} wider {dx:.0f} | standing: axis {-(hip[1]-ank[1])*1000:.0f} mm ahead of ankle, {-(hip[1]-c[1])*1000:.0f} ahead of the CoM of all it carries ({M_.sum():.2f} kg)')
for rl in (True,False):
    w.use_policy=rl
    for v in (.08,.12):
        w.setup(); w.reset(); w.command(v,0,0)
        while w.time<12 and w.step(): pass
        L=np.sqrt(np.array(w.log)[100:,6:18].mean(0)).reshape(2,6).max(0) if len(w.log)>150 else np.zeros(6)
        print(f"   {'RL  ' if rl else 'plan'} {v*100:.0f} cm/s: {'ok ' if not w.fallen else 'fell %.1fs'%w.time} yaw {L[0]:.2f} roll {L[1]:.2f} hip pitch {L[2]:.2f} knee {L[3]:.2f} ankle {L[4]:.2f} {L[5]:.2f}",flush=True)
p.unlink()
