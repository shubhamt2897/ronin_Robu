"""python film3.py out.mp4 CLIP RUN.npz   person | fitted to Ronin | Ronin with physics, at the same moment of the movement"""
import sys,subprocess,mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont
import side as S
from scipy.spatial.transform import Rotation as R
out,clip,run=sys.argv[1:4]; z,r=np.load(clip+'.npz'),np.load(run); m,d,W,H=S.m,S.d,S.W,S.H; F=S.F
Q,HP,nm,par=z['Q'],z['HP'],list(z['names']),z['par']; fr,ph=r['frames'],r['ph']; per=len(fr)/len(ph)
f=R.from_quat(Q[-1,3:7],scalar_first=True).apply([0,-1,0]); az=np.degrees(np.arctan2(f[1],f[0]))+180+65
def fwd(q): v=R.from_quat(q[3:7],scalar_first=True).apply([0,-1,0]); return v
p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1260x480','-r','20','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','20',out],stdin=subprocess.PIPE)
c=S.cam; c.elevation=-10; keep=[]
def crop(): return np.array(Image.fromarray(S.ren.render()[:, 240:720]).resize((420,472)))
def hold(txts,im,foot):
    a=Image.new('RGB',(1260,480),(237,240,247)); [a.paste(Image.fromarray(x),(i*420,8)) for i,x in enumerate(im)]; D=ImageDraw.Draw(a)
    for i,t in enumerate(txts): D.text((i*420+14,14),t,fill=(30,50,90),font=ImageFont.truetype(F.path,19))
    D.text((854,40),foot,fill=(150,50,30) ,font=ImageFont.truetype(F.path,16)); return np.array(a)
N=min(len(ph),int(20*11)); 
for i in range(N):
    k=min(len(Q)-1,int(ph[i]*25)); im=[]
    ctr=HP[k,nm.index('Hips')]; c.azimuth,c.distance=az,1.55
    c.lookat[:]=[ctr[0],ctr[1],.28]; d.qpos[:]=Q[k]; d.qpos[0]+=50; mujoco.mj_forward(m,d); S.ren.update_scene(d,c,S.opt); sc=S.ren.scene
    for j in range(len(nm)):
        if par[j]<0 or np.linalg.norm(HP[k,j]-HP[k,par[j]])<1e-4 or any(w in nm[j] for w in('Thumb','Index','Finger')): continue
        g=sc.geoms[sc.ngeom]; mujoco.mjv_initGeom(g,3,np.zeros(3),np.zeros(3),np.zeros(9),np.array([.25,.35,.55,1],np.float32)); mujoco.mjv_connector(g,3,.016,HP[k,par[j]],HP[k,j]); sc.ngeom+=1
    im.append(crop())
    for q in(Q[k],fr[int(i*per)]):
        d.qpos[:]=q; mujoco.mj_forward(m,d); x=d.xipos[m.body("pelvis").id]; c.lookat[:]=[x[0],x[1],.28]; S.ren.update_scene(d,c,S.opt); im.append(crop())
    a=hold(('1  Recorded person','2  Fitted, no physics','3  Real servo torque'),im,'with physics, planner, not trained'); p.stdin.write(a.tobytes()); 
    if i%(N//8)==0: keep.append(a)
[p.stdin.write(a.tobytes()) for _ in range(20)]; p.stdin.close(); p.wait(); Image.fromarray(np.vstack(keep[:8])).resize((840,320*8)).save('film3.png')
