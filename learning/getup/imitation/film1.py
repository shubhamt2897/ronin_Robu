"""film1.py out.mp4 "title" "subtitle" run.npz[,from,to] ...   one after the other"""
import sys,subprocess,numpy as np,mujoco,side as S
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation as R
m,d=S.m,S.d; m.vis.headlight.ambient[:]=.35; m.vis.headlight.diffuse[:]=.55; out,ti,su=sys.argv[1:4]; F1,F2=ImageFont.truetype(S.F.path,24),ImageFont.truetype(S.F.path.replace('-Bold',''),18); W,H=960,540
p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','25','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','20',out],stdin=subprocess.PIPE); keep=[]
for a in sys.argv[4:]:
    a=a.split(','); z=np.load(a[0]); fr=z['frames']; fps=50. if len(fr)and'share' in z.files else 1/(.05/3) ; k=np.arange(0,len(fr),fps/25).astype(int); lab=a[1] if len(a)>1 else ''
    v=R.from_quat(fr[-1,3:7],scalar_first=True).apply([0,-1,0]); az=np.degrees(np.arctan2(v[1],v[0]))+180+float(__import__("os").environ.get("AZ","50")); look=None
    for n,i in enumerate(k):
        d.qpos[:]=fr[i]; mujoco.mj_forward(m,d); x=d.xipos[m.body('pelvis').id][:2].copy(); look=x if look is None else look*.93+x*.07
        S.cam.azimuth,S.cam.elevation,S.cam.distance=az+n*.05,-10,1.6; S.cam.lookat[:]=[*look,.29]; S.ren.update_scene(d,S.cam,S.opt); im=Image.fromarray(S.ren.render()); D=ImageDraw.Draw(im); D.text((24,18),ti,fill=(30,50,90),font=F1); D.text((24,50),su,fill=(150,50,30),font=F2); D.text((24,505),f'{lab}   {n/25:.1f} s',fill=(230,230,230),font=F2); q=np.array(im); p.stdin.write(q.tobytes())
        if n%max(1,len(k)//6)==0: keep.append(im.resize((480,270)))
    for _ in range(20): p.stdin.write(q.tobytes())
p.stdin.close(); p.wait(); keep=keep[:12]; n=len(keep); W2=np.full((270*((n+2)//3),1440,3),255,np.uint8)
for i,k in enumerate(keep): W2[270*(i//3):270*(i//3)+270,480*(i%3):480*(i%3)+480]=np.array(k)
Image.fromarray(W2).save(out.replace('mp4','png'))
