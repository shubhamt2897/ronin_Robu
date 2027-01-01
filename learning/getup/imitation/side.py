"""python side.py out.mp4|out.png clip...   person (grey skeleton) left, Ronin right"""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import subprocess,mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont
import env as G
s0=G.side_names.load(G.C.robot_file(None),G.C.VERSION); sky=s0.add_texture(); sky.name,sky.type,sky.builtin='sky',mujoco.mjtTexture.mjTEXTURE_SKYBOX,mujoco.mjtBuiltin.mjBUILTIN_FLAT
sky.rgb1,sky.rgb2,sky.width,sky.height=[.93,.94,.97],[.93,.94,.97],64,384
m=s0.compile(); d=mujoco.MjData(m); W,H=960,540; m.vis.global_.offwidth,m.vis.global_.offheight=W,H
ren,opt,cam=mujoco.Renderer(m,H,W),mujoco.MjvOption(),mujoco.MjvCamera(); ren.scene.flags[0]=ren.scene.flags[2]=0
opt.geomgroup[3]=opt.sitegroup[5]=0; F=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',22)
def frames(c,every=1):
    z=np.load(c+'.npz'); Q=z['Q'];HP=z['HP'];nm=list(z['names']);par=z['par']; y=-Q[-1,3:7]
    X=np.zeros(9); mujoco.mju_quat2Mat(X,Q[-1,3:7]); f=-X.reshape(3,3)[:,1]; az=np.degrees(np.arctan2(f[1],f[0]))+180+50
    right=np.array([np.sin(np.radians(az)),-np.cos(np.radians(az)),0])
    mid=np.array([*Q[:,:2].mean(0),0]); hz=HP[...,2].min()
    for k in range(0,len(Q),every):
        d.qpos[:]=Q[k]; d.qpos[:3]+=right*.42; mujoco.mj_forward(m,d)
        cam.azimuth,cam.elevation,cam.distance=az,-12,1.75; cam.lookat[:]=mid+[0,0,.3]; ren.update_scene(d,cam,opt)
        P=HP[k]-right*.42; sc=ren.scene
        for j in range(len(nm)):
            if par[j]<0 or 'Thumb' in nm[j] or 'Index' in nm[j] or 'Finger' in nm[j]: continue
            g=sc.geoms[sc.ngeom]; mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.zeros(9),np.array([.25,.35,.55,1],np.float32))
            if np.linalg.norm(P[j]-P[par[j]])<1e-4: continue
            mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,.016,P[par[j]],P[j]); sc.ngeom+=1
        im=Image.fromarray(ren.render()); D=ImageDraw.Draw(im); D.text((130,20),'Recorded person',fill=(40,60,100),font=F); D.text((560,20),'Fitted to Ronin (no physics)',fill=(40,60,100),font=F); D.text((20,505),c+'  %.1f s'%(k/25),fill=(90,90,90),font=F); yield np.array(im)
if __name__=='__main__':
    out=sys.argv[1]
    if out.endswith('png'):
        rows=[]
        for c in sys.argv[2:]:
            a=list(frames(c,1)); k=np.linspace(0,len(a)-1,12).astype(int); a=[np.array(Image.fromarray(a[i]).resize((400,225))) for i in k]; rows+=[np.hstack(a[:4]),np.hstack(a[4:8]),np.hstack(a[8:])]
        Image.fromarray(np.vstack(rows)).save(out)
    else:
        p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','25','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','20',out],stdin=subprocess.PIPE)
        for c in sys.argv[2:]:
            for a in frames(c): p.stdin.write(a.tobytes())
        p.stdin.close(); p.wait()
