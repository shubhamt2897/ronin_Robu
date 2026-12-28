"""Draws the pictures of learning/VERSIONS.md: one per version, with side roll, foot lift and servo load.

    python tools/draw_versions.py 5_standing                       # versions of the list V below
    python tools/draw_versions.py "6_best=6  Best of three=learning/learning_v2/pretrained/humanoid_2_uneven.npz"
"""
import os
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
WHICH, OUT = sys.argv[1:], ROOT / "learning" / "images" / "versions"
sys.argv = ["x", "--robot", "humanoid", "--stage", "rough"]
sys.path.insert(0, str(ROOT / "learning"))
os.chdir(ROOT / "learning")
import mujoco
import numpy as np

import config as C
import methods
from sim import Walker
from PIL import Image, ImageDraw, ImageFont
P = ROOT / "learning" / "learning_v2" / "pretrained" / "versions"
V = {"1_plan": ("1  Planned walk", methods.NoPolicy(), None), "2_corrections": ('2  Plan and corrections  (learning, "v1")', None, None),
     "3_copy": ("3  Copied walk  (start of learning_v2)", None, P / "3_copied.npz"),
     "4_rewards": ("4  Learned from rewards, 33 million steps", None, P / "4_rewards.npz"),
     "5_standing": ("5  Standing fixed, 60 million steps", None, P / "5_standing.npz")}
for k, x in enumerate(WHICH):
    if "=" in x:
        key, title, path = x.split("=")
        V[key], WHICH[k] = (title, None, ROOT / path), key
B=lambda s: ImageFont.truetype('DejaVuSans-Bold.ttf',s); N=lambda s: ImageFont.truetype('DejaVuSans.ttf',s)
INK=(29,39,51);GREY=(107,107,107);RED=(200,40,30)
old,_,_=methods.load('corrected',None)
LEG=['yaw','hip','thigh','shin','foot']; 
def col(v):
    x=[0,.6,1.0,1.5,3.0]; c=np.array([[.87,.90,.94],[.98,.86,.45],[.95,.50,.15],[.80,.12,.10],[.45,.02,.08]]); return [np.interp(v,x,c[:,i]) for i in range(3)]
W,H=460,560
def run(w,v,T):
    w.setup(seed=0); w.reset(); Q=[];F=[];Z=[]; real=mujoco.mj_step; acc=[]
    def st(m,d): real(m,d); acc.append((((d.actuator_force[w.leg]-w.drag*d.actuator_velocity[w.leg])/w.rated)**2).copy())
    mujoco.mj_step=st
    while w.time<T and not w.fallen:
        w.command(v,0,0); w.step(); Q.append(w.d.qpos.copy()); Z.append([w.d.geom_xpos[k,2]-abs(w.d.geom_xmat[k].reshape(3,3)[2,1])*.075-abs(w.d.geom_xmat[k].reshape(3,3)[2,0])*.038 for k in w.sole])
    mujoco.mj_step=real; n=len(acc)//4; return np.array(Q),np.array(Z)*1000,np.sqrt(np.mean(acc[n:],0))
def shot(m,d,r,seg,cam,opt):
    r.update_scene(d,cam,opt); im=r.render().copy().astype(float); seg.enable_segmentation_rendering(); seg.update_scene(d,cam,opt); s=seg.render(); g=s[...,0]; ok=(s[...,1]==mujoco.mjtObj.mjOBJ_GEOM)&(g>=0); a=np.zeros(g.shape,bool); a[ok]=m.geom_bodyid[g[ok]]>0
    sc=r.scene.camera; pos=np.mean([c.pos for c in sc],0); f=np.array(sc[0].forward); u=np.array(sc[0].up); rt=np.cross(f,u); nr=sc[0].frustum_near; tp=sc[0].frustum_top
    def P(x): v=np.array(x)-pos; z=v@f; k=H/2/(tp/nr); return (W/2+k*(v@rt)/z, H/2-k*(v@u)/z)
    im=np.where(a[...,None],np.clip(im*1.0,0,255),np.array([232,236,242.])); return im,a,P
def label(D,xy,t,f,c,an='mm'): D.text(xy,t,font=f,fill=c,anchor=an,stroke_width=3,stroke_fill=(232,236,242))
for key in WHICH:
    title,p,f=V[key]; w=Walker(p if p is not None else old,False,C.HANDS,C.SHORT_ARMS)
    if f: w.new_policy,w.method=methods.RewardsPolicy(pathlib.Path(f)),'rewards'
    w.delay=.01/C.SIM_DT; Q,Z,L=run(w,.08,16); Qs,_,Ls=run(w,0,10)
    m=w.m; d=mujoco.MjData(m); r=mujoco.Renderer(m,H,W); seg=mujoco.Renderer(m,H,W); opt=mujoco.MjvOption(); opt.geomgroup[3]=0; opt.sitegroup[5]=0; cam=mujoco.MjvCamera(); base=m.geom_rgba.copy(); mat=m.geom_matid.copy()
    def put(q): d.qpos[:]=q; d.qpos[0:2]=0; mujoco.mj_forward(m,d)
    q=Q[200:]; g=np.degrees(np.arcsin(2*(q[:,4]*q[:,6]-q[:,3]*q[:,5]))); lo,hi=np.percentile(g,2),np.percentile(g,98); i,j=np.abs(g-lo).argmin(),np.abs(g-hi).argmin(); pan=[]
    # 1 roll: both extremes on top of each other
    cam.azimuth,cam.elevation,cam.distance=90,-3,1.22; cam.lookat[:]=[0,0,.40]; ims=[];lines=[]
    for k in (i,j):
        put(q[k]); im,a,P=shot(m,d,r,seg,cam,opt); ims.append((im,a)); b=d.body('pelvis'); up=b.xmat.reshape(3,3)[:,2]; o=b.xpos+up*.0; lines.append((P(o+up*.36),P(o+up*.86)))
    (a1,m1),(a2,m2)=ims; im=np.where((m1&m2)[...,None],.5*a1+.5*a2,np.where(m1[...,None],.6*a1+.4*np.array([232,236,242.]),np.where(m2[...,None],.6*a2+.4*np.array([232,236,242.]),np.array([232,236,242.]))))
    I=Image.fromarray(im.clip(0,255).astype(np.uint8)); D=ImageDraw.Draw(I)
    for (s,e),c in zip(lines,((37,99,201),(217,98,15))): D.line([s,e],fill=c,width=6)
    pan.append((I,'Rolls side to side',f'{hi-lo:.0f}°')); 
    # 2 lift
    zz=Z[200:]; k0=1; floor=np.percentile(zz[:,k0],5); up=(zz[:,k0]-floor)>4; e=np.flatnonzero(np.diff(up.astype(int))); pk=[s+1+int(np.argmax(zz[s+1:t+1,k0])) for s,t in zip(e[:-1],e[1:]) if up[s+1]]
    med=np.median([zz[t,k0]-floor for t in pk]); t=min(pk,key=lambda t:abs(zz[t,k0]-floor-med)); put(q[t]); cam.azimuth,cam.elevation,cam.distance=0,-2,.62; s=w.sole[k0]; cam.lookat[:]=[d.geom_xpos[s,0],d.geom_xpos[s,1],.10]; im,a,P=shot(m,d,r,seg,cam,opt); I=Image.fromarray(im.astype(np.uint8)); D=ImageDraw.Draw(I)
    c4=[d.geom_xpos[s]+d.geom_xmat[s].reshape(3,3)@np.array([x*.038,y*.075,-.0025]) for x in(1,-1) for y in(1,-1)]; low=min(c4,key=lambda v:v[2]); gl=d.geom_xpos[w.sole[0]][2]-.0025; a0=P([low[0],low[1],gl]); a1_=P(low); yy=a0[1]; D.line([(20,yy),(W-20,yy)],fill=GREY,width=3); D.line([(a1_[0],a1_[1]),(a1_[0],yy)],fill=RED,width=5)
    pan.append((I,'Lifts the foot',f'{med:.0f} mm'))
    # 3 and 4 load
    bodies={'l':[f'{x}_l' for x in ('yaw','hip','thigh','shin')],'r':[f'{x}_r' for x in ('yaw','hip','thigh','shin')]}
    for Lx,qq,ttl in ((L,q[t],'Servo load, walking'),(Ls,Qs[-1],'Servo load, standing')):
        put(qq); m.geom_matid[:]=-1; m.geom_rgba[:]=base; m.geom_rgba[:,:3]=.80
        for side,off in (('l',0),('r',6)):
            for x,k in (('yaw',0),('hip',1),('thigh',2),('shin',3),('cross',4),('foot',4)):
                v=max(Lx[off+4],Lx[off+5]) if k==4 else Lx[off+k]; ids=np.flatnonzero(m.geom_bodyid==m.body(f'{x}_{side}').id); m.geom_rgba[ids,:3]=col(v)
        cam.azimuth,cam.elevation,cam.distance=90,-4,.98; cam.lookat[:]=[d.body('pelvis').xpos[0],0,.215]; im,a,P=shot(m,d,r,seg,cam,opt); I=Image.fromarray(im.astype(np.uint8)); D=ImageDraw.Draw(I)
        for side,off,sx in (('l',0,1),('r',6,-1)):
            last=-99
            for jn,k,nm in (('hip_roll',1,'hip roll'),('hip_pitch',2,'hip pitch'),('knee',3,'knee'),('ankle_pitch',4,'ankle')):
                v=max(Lx[off+4],Lx[off+5]) if k==4 else Lx[off+k]; x,y=P(d.xanchor[m.joint(('left_' if side=='l' else 'right_')+jn).id]); right=side=='l'; tx=W-12 if right else 12; ly=max(y,last+46); last=ly; D.line([(x+(18 if right else -18),y),(tx+(-66 if right else 66),ly)],fill=(120,128,140),width=2); y=ly; label(D,(tx,y),f'{v:.1f}×',B(21),RED if v>1.05 else INK,'rm' if right else 'lm'); 
                label(D,(tx,y+20),nm,N(14),GREY,'rm' if right else 'lm')
        mx=Lx.max(); pan.append((I,ttl,f'{mx:.1f}×')); m.geom_rgba[:]=base; m.geom_matid[:]=mat
    out=Image.new('RGB',(4*W+30,H+120),'white'); D=ImageDraw.Draw(out); D.text((24,14),title,font=B(28),fill=INK)
    for n,(I,a,b) in enumerate(pan): out.paste(I,(n*(W+10),112)); D.text((n*(W+10)+24,66),a+'  ',font=N(20),fill=GREY); D.text((n*(W+10)+24+D.textlength(a+'  ',font=N(20)),60),b,font=B(27),fill=RED if (n>1 and float(b[:-1])>1.05) or (n==0 and float(b[:-1])>5) else INK)
    out.save(f'{OUT}/version_{key}.png'); print(key,'roll %.1f lift %.0f walk max %.2f stand max %.2f'%(hi-lo,med,L.max(),Ls.max()),'fell' if w.fallen else '',flush=True)
