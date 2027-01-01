import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np,mujoco,mpc,env as G,side
from PIL import Image
z=np.load(sys.argv[1]); pl=mpc.Planner(threads=1,samples=4).prepare(); m,d=pl.m,pl.d
m2,d2=side.m,side.d; ims=[]
hk=np.load(G.HERE/'halfkneel.npz')
def show(q,t):
    d.qpos[:]=q; d.qvel[:]=0; mujoco.mj_forward(m,d); con=sorted({m.geom(c.geom2 if c.geom1==0 else c.geom1).name for c in d.contact[:d.ncon] if 0 in(c.geom1,c.geom2)})
    s=d.sensordata; com=s[pl.a['com']]; X=d.xmat[m.body('pelvis').id].reshape(3,3); f=-X[:2,1]; f/=np.linalg.norm(f)
    ah=lambda g:100*((s[pl.a[g]][:2]-com[:2])@f)
    print(t,'torso %.0f cm upright %.2f'%(s[pl.a['torso']][2]*100,s[pl.a['up']][2]),'| foot ahead of the weight, cm: L %.0f R %.0f'%(ah('posL'),ah('posR')),'|',con)
    for j in('hip_roll','hip_pitch','knee','ankle_pitch'): print('    ',j,[round(float(np.degrees(q[m.jnt_qposadr[m.joint(a+j).id]]))) for a in('left_','right_')],end='')
    print()
    for off in(20,110):
        side.cam.azimuth=np.degrees(np.arctan2(f[1],f[0]))+180+off; side.cam.elevation=-8; side.cam.distance=1.2; side.cam.lookat[:]=[q[0],q[1],.28]
        d2.qpos[:]=q; mujoco.mj_forward(m2,d2); side.ren.update_scene(d2,side.cam,side.opt); ims.append(side.ren.render()[:, 210:750].copy())
show(hk['qpos'],'known half kneel')
for k in(90,115,140,300): show(z['qpos'][k],'run %.1f s'%(k*.05))
U=z['load']; n=[m.actuator(i).name for i in range(m.nu)]; w=U[int(10/.05*13):].mean(0); print('servo share while stuck',{n[i]:round(float(w[i]),2) for i in np.argsort(-w)[:9]})
Image.fromarray(np.vstack([np.hstack(ims[0::2]),np.hstack(ims[1::2])])).resize((1500,600)).save('stuck.png')
