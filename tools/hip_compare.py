'''Compares hip layouts: servo loads and the 35 walking tests.

Run inside learning/:  python ../tools/hip_compare.py A      (now, A, B, "B long thigh" or "A long thigh")
'''
import tempfile
import sys,re,os,io,contextlib,pathlib,json; sys.path.insert(0,'.')
import numpy as np, mujoco, config as C
V={'A long thigh':dict(p=(43,-8),hi=(36,-6),th=30),'now':dict(lean=.07),'A':dict(p=(43,-8),hi=(36,-6)),'B':dict(p=(43,30),rz=-8,yi=(12,-4),hi=(20,22)),'B long thigh':dict(p=(43,30),rz=-8,yi=(12,-4),hi=(20,22),th=30)}
name=sys.argv[1]; v=V[name]; tag=name.replace(' ','_'); lean=v.get('lean',0.)
s=C.robot_file('jaw',False).read_text()
def shift(body,y,z,tagname='body'):
    global s
    s,n=re.subn(rf'(<body name="{body}_[rl]" )pos="(\S+) (\S+) (\S+)"',lambda m:f'{m[1]}pos="{m[2]} {float(m[3])+y/1000:.6g} {float(m[4])+z/1000:.6g}"',s); assert n==2,(body,n)
def inert(body,y,z):
    global s
    s,n=re.subn(rf'(<body name="{body}_[rl]"[^>]*>(?:(?!<body).)*?<inertial [^>]*?pos=")(\S+) (\S+) ([^"\s]+)"',lambda m:f'{m[1]}{m[2]} {float(m[3])+y/1000:.6g} {float(m[4])+z/1000:.6g}"',s,flags=re.S); assert n==2,(body,n)
if 'p' in v: shift('thigh',*v['p'])
if 'rz' in v: shift('hip',0,v['rz'])
if 'th' in v: shift('shin',0,-v['th'])
if 'yi' in v: inert('yaw',*v['yi'])
if 'hi' in v: inert('hip',*v['hi'])
up=-(v.get('rz',0)+v.get('p',(0,0))[1]-v.get('th',0))/1000       # leg longer or shorter: start with the soles on the floor
def key(m):
    q=m[2].split(); q[2]=f'{float(q[2])+up:.6g}'; return m[1]+' '.join(q)+'"'
s,n=re.subn(r'(<key [^>]*?qpos=")([^"]*)"',key,s); assert n>=1
p=C.robot_file('jaw',False).with_name(f'tmpc_{tag}_scene.xml'); p.write_text(s)
C.robot_file=lambda *a,**k:p; C.LEAN=lean; C.REFERENCE=pathlib.Path(tempfile.gettempdir())/f'refc_{tag}.npz'
import model
_sp=model.start_pose
def sp2(m):
    q=_sp(m); q[2]+=up; return q
model.start_pose=sp2
import make_reference as M; M.STYLE['lean']=lean
with contextlib.redirect_stdout(io.StringIO()): M.main()
import gait; from policy import NumpyPolicy; from sim import Walker
gait.Reference.__init__.__defaults__=(C.REFERENCE,)
import evaluate as E
w=Walker(NumpyPolicy('pretrained/ronin_v0.11_walk.npz'),False,'jaw',False); m,d=w.m,w.d; w.reset()
out=dict(name=name,mass=float(m.body_mass.sum()),height=float(d.geom_xpos[:,2].max()),pelvis=float(d.body('pelvis').xpos[2]))
h=d.joint('right_hip_pitch').xanchor; out['axis_height']=float(h[2]); out['sole']=float(d.geom('sole_R').xpos[2]); print(name,'height %.0f mm, sole %.1f, up %.0f'%(out['height']*1000,out['sole']*1000,up*1000),flush=True)
for rl in(False,True):
    w.use_policy=rl
    for sp in(8,12,16,20):
        L=[];ok=0
        for k in range(3):
            w.setup(seed=k); w.reset(); w.command(sp/100,0,0)
            while w.time<12 and w.step(): pass
            ok+=not w.fallen
            if len(w.log)>150: L.append(np.sqrt(np.array(w.log)[100:,6:18].mean(0)).reshape(2,6).max(0))
        L=np.mean(L,0) if L else np.zeros(6); out[f"{'rl' if rl else 'plan'}{sp}"]=[ok]+L.round(2).tolist(); print(name,'RL' if rl else 'plan',sp,ok,L.round(2),flush=True)
w.use_policy=True; R={}
for t in E.TESTS:
    R[t[0]]=sum(bool(E.run_test(w,t[1],t[2],False,k)['ok']) for k in range(4))
out['tests']=R; print(name,'tests',sum(R.values()),'/',4*len(R),{k:x for k,x in R.items() if x<4},flush=True)
json.dump(out,open(os.path.join(tempfile.gettempdir(),f'cmp_{tag}.json'),'w'))

p.unlink()
