import sys,numpy as np,mujoco,side as S
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation as R
F=ImageFont.truetype(S.F.path,15); m,d=S.m,S.d; out=sys.argv[1]; rows=[]
for f in sys.argv[2:]:
    f,a,b=f.split(','); Q=np.load(f)['Q']; k=np.linspace(int(float(a)*25),min(len(Q)-1,int(float(b)*25)),12).astype(int); im=[]
    v=R.from_quat(Q[-1,3:7],scalar_first=True).apply([0,-1,0]); az=np.degrees(np.arctan2(v[1],v[0]))+180+50
    for i in k:
        d.qpos[:]=Q[i]; mujoco.mj_forward(m,d); x=d.xipos[m.body('pelvis').id]; S.cam.azimuth,S.cam.elevation,S.cam.distance=az,-10,1.45; S.cam.lookat[:]=[x[0],x[1],.27]; S.ren.update_scene(d,S.cam,S.opt); q=Image.fromarray(S.ren.render()[:,240:720]).resize((300,337)); ImageDraw.Draw(q).text((8,8),f'{f[:-4]}  {i/25:.1f} s',fill=(30,50,90),font=F); im.append(np.array(q))
    rows+=[np.hstack(im[:6]),np.hstack(im[6:])]
Image.fromarray(np.vstack(rows)).save(out)
