import sys; sys.path.insert(0,'/home/claude/imit'); import subprocess,glob,os,numpy as np,mujoco,side as S
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation as R
m,d=S.m,S.d; m.vis.headlight.ambient[:]=.35; m.vis.headlight.diffuse[:]=.55; out,ti,su=sys.argv[1:4]; w,h=320,216; C,Rw=5,4; W,H=C*w,Rw*h+64; W+=W%2
F=lambda s:ImageFont.truetype(S.F.path,s); ren=mujoco.Renderer(m,h,w); p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','12.5','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','23',out],stdin=subprocess.PIPE)
Z=[]
for s in range(101,121):
    f=f'/home/claude/imit/run/solo_h6_random_{s}.npz'
    if os.path.exists(f): z=np.load(f); Z.append((s,z['frames'],int(z['change']),int(z['change2']),bool(z['won'])))
    else:
        g=f'/home/claude/imit/run/h5_random_{s}.npz'; z=np.load(g) if os.path.exists(g) else None; fr=z['frames'][::1] if z is not None else None; Z.append((s,fr,10**9,10**9,False))
n=max(len(f) for _,f,_,_,_ in Z if f is not None); T=min(int(n/4),212); look=[None]*20; az=[]
for s,f,*_ in Z:
    if f is None: az.append(0); continue
    v=R.from_quat(f[min(len(f)-1,900),3:7],scalar_first=True).apply([0,-1,0]); az.append(np.degrees(np.arctan2(v[1],v[0]))+125)
import time; t0=time.time()
for t in range(T+20):
    if t%20==0: print(t,T,round(time.time()-t0),flush=True)
    im=Image.new('RGB',(W,H),(255,255,255)); D=ImageDraw.Draw(im); D.text((14,8),ti,fill=(30,50,90),font=F(22)); D.text((14,36),su,fill=(150,50,30),font=F(15))
    for j,(s,f,a,b,won) in enumerate(Z):
        x0,y0=(j%C)*w,64+(j//C)*h; end=t>=T
        if f is None: D.text((x0+10,y0+90),'planner found no way',fill=(150,50,30),font=F(15)); continue
        i=min(int(t*4),len(f)-1); d.qpos[:]=f[i]; mujoco.mj_forward(m,d); x=d.xipos[m.body('pelvis').id][:2].copy(); look[j]=x if look[j] is None else look[j]*.93+x*.07
        S.cam.azimuth,S.cam.elevation,S.cam.distance=az[j],-10,1.55; S.cam.lookat[:]=[*look[j],.29]; ren.update_scene(d,S.cam,S.opt); ren.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0; ren.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION]=0; im.paste(Image.fromarray(ren.render()),(x0,y0)); D.text((x0+8,y0+6),f'Drop {s}',fill=(30,50,90),font=F(14)); D.text((x0+8,y0+h-22),'planner' if i<a else 'old network' if i<b else 'NEW network',fill=(235,235,235),font=F(13))
        if i>=len(f)-1 or end: D.text((x0+w-74,y0+6),'stands' if won else 'falls',fill=(20,130,60) if won else (200,30,30),font=F(15))
    p.stdin.write(np.array(im).tobytes())
    if t==T+5: im.save('/tmp/g3_end.png')
    if t==T//2: im.save('/tmp/g3_mid.png')
p.stdin.close(); p.wait()
