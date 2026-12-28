
"""Fits a recorded human walk to Ronin's legs (retargeting), with GMR: github.com/YanjieZe/GMR, MIT license.

    git clone --depth 1 https://github.com/YanjieZe/GMR.git
    pip install mink "qpsolvers[daqp]" daqp rich scipy
    python tools/fit_human_walk.py learning/motions/cmu/007/07_04.bvh fitted/07_04 --gmr GMR

Writes fitted/07_04.npz: Q (whole-body positions, one row per dt seconds). Positions only: nobody has checked yet whether the robot can
balance or carry them. The arms stay in the standing pose.
"""
import sys, types, json, importlib.util, glob, pathlib
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as R
ROOT=pathlib.Path(__file__).resolve().parents[1]
if len(sys.argv)<5: raise SystemExit(__doc__)
clip=sys.argv[1]; outf=sys.argv[2]; pathlib.Path(outf).parent.mkdir(parents=True,exist_ok=True)
G=sys.argv[sys.argv.index('--gmr')+1]+'/general_motion_retargeting/'
XML=glob.glob(str(ROOT)+'/ronin_stacks/v0.12.3/*humanoid*scene.xml'); XML=[x for x in XML if 'three' not in x and 'short' not in x][0]
# ---- BVH
def bvh(path):
    L=open(path).read().split('\n'); J=[]; st=[]; i=0
    while not L[i].strip().startswith('MOTION'):
        t=L[i].split()
        if t and t[0] in('ROOT','JOINT','End'): J.append(dict(n=t[1] if t[0]!='End' else J[-1]['n']+'_end',p=st[-1] if st else -1,c=[])); 
        elif t and t[0]=='{': st.append(len(J)-1)
        elif t and t[0]=='}': st.pop()
        elif t and t[0]=='OFFSET': J[-1]['o']=np.array(t[1:],float)
        elif t and t[0]=='CHANNELS': J[-1]['c']=t[2:]
        i+=1
    dt=float(L[i+2].split()[-1]); D=np.array([x.split() for x in L[i+3:] if x.strip()],float); return J,D,dt
J,D,dt=bvh(clip); U=0.05644
A=R.from_matrix([[1,0,0],[0,0,-1],[0,1,0]])        # y up -> z up, facing -y like the robot
def fk(f):
    P=[];Q=[];k=0
    for j in J:
        o=j['o'].copy(); r=R.identity()
        for c in j['c']:
            v=f[k]; k+=1
            if 'position' in c: o['XYZ'.index(c[0])]=v if j['p']<0 else o['XYZ'.index(c[0])]
            else: r=r*R.from_euler(c[0],v,degrees=True)
        if j['p']<0: P.append(o);Q.append(r)
        else: P.append(P[j['p']]+Q[j['p']].apply(o)); Q.append(Q[j['p']]*r)
    return {j['n']:(A.apply(p)*U,A*q*A.inv()) for j,p,q in zip(J,P,Q)}
rest=fk(np.r_[np.zeros(6),np.zeros(D.shape[1]-6)]); 
leg=np.linalg.norm(rest['LeftUpLeg'][0]-rest['LeftLeg'][0]),np.linalg.norm(rest['LeftLeg'][0]-rest['LeftFoot'][0])
m=mujoco.MjModel.from_xml_path(XML); d=mujoco.MjData(m); mujoco.mj_resetData(m,d); mujoco.mj_forward(m,d)
for s,t in (('left',1),('right',-1)):
    for n,v in (('shoulder_pan',-1.55),('shoulder_lift',-.15),('elbow_flex',-.75),('wrist_flex',-.13),('wrist_roll',-1.54)):
        try: d.qpos[m.joint(s+'_'+n).qposadr[0]]=v*t
        except KeyError: pass
mujoco.mj_forward(m,d); q0=d.qpos.copy(); ARM=[j for j in range(m.njnt) if any(k in (m.joint(j).name or '') for k in ('shoulder','elbow','wrist','grip'))]
hz=lambda n: d.xanchor[m.joint(n).id]
rl=np.linalg.norm(hz('left_hip_pitch')-hz('left_knee')),np.linalg.norm(hz('left_knee')-hz('left_ankle_pitch')); K=sum(rl)/sum(leg)
print('human thigh/shin %.2f/%.2f m, Ronin %.3f/%.3f m, scale %.3f'%(*leg,*rl,K))
MAP={'pelvis':('Hips',0,10),'thigh_l':('LeftUpLeg',0,3),'shin_l':('LeftLeg',0,3),'foot_l':('LeftFoot',100,10),'thigh_r':('RightUpLeg',0,3),'shin_r':('RightLeg',0,3),'foot_r':('RightFoot',100,10)}
t1={};t2={}
for b,(h,p,o) in MAP.items():
    off=(rest[h][1].inv()*R.from_quat(d.body(b).xquat,scalar_first=True)).as_quat(scalar_first=True).tolist()
    po=[0,0,0]
    t1[b]=[h,p,o,po,off]; t2[b]=[h,p if p else 10,o,po,off]
# the body origins of Ronin differ from the human joints: measure the constant offset in the rest pose
hs={h:rest[h][0]-rest['Hips'][0] for h in ('Hips','LeftUpLeg','RightUpLeg','LeftLeg','RightLeg','LeftFoot','RightFoot')}
for T in (t1,t2):
    for b in T:
        h=T[b][0]; side='left' if h[0]=='L' else 'right'
        j={'UpLeg':'hip_pitch','Leg':'knee','Foot':'ankle_pitch'}; key=[k for k in ('UpLeg','Foot','Leg') if h.endswith(k)]
        anchor=hz(side+'_'+j[key[0]]) if key else (hz('left_hip_pitch')+hz('right_hip_pitch'))/2
        T[b][3]=(d.body(b).xmat.reshape(3,3).T@(d.body(b).xpos-anchor)).tolist()
        if key and key[0]!='Foot': T[b][1]=0
cfg=dict(robot_root_name='pelvis',human_root_name='Hips',ground_height=0.0,human_height_assumption=1.8,use_ik_match_table1=True,use_ik_match_table2=True,human_scale_table={v[0]:K for v in MAP.values()},ik_match_table1=t1,ik_match_table2=t2)
json.dump(cfg,open(outf+'_config.json','w'),indent=1)
pk=types.ModuleType('gmr'); pk.__path__=[G]; sys.modules['gmr']=pk
pr=types.ModuleType('gmr.params'); pr.IK_CONFIG_DICT={'bvh':{'ronin':outf+'_config.json'}}; pr.ROBOT_XML_DICT={'ronin':XML}; sys.modules['gmr.params']=pr
sp=importlib.util.spec_from_file_location('gmr.motion_retarget',G+'motion_retarget.py'); mod=importlib.util.module_from_spec(sp); sys.modules['gmr.motion_retarget']=mod; sp.loader.exec_module(mod)
g=mod.GeneralMotionRetargeting('bvh','ronin',verbose=False); g.configuration.update(q0)
step=max(1,round(1/60/dt)); F=D[1:][::step]; Dt=dt*step
H=[fk(f) for f in F]
# hip width: keep Ronin's own. Scale side distance of the feet to the hips
def heading(h): 
    v=h['LeftUpLeg'][0]-h['RightUpLeg'][0]; return np.arctan2(v[1],v[0])
way=H[-1]['Hips'][0]-H[0]['Hips'][0]; turn=R.from_euler('z',-(np.arctan2(way[1],way[0])+np.pi/2)); o=H[0]['Hips'][0].copy(); o[2]=0
H=[{k:(turn.apply(p-o),turn*q) for k,(p,q) in h.items()} for h in H]
zf=min(min(h['LeftFoot'][0][2],h['RightFoot'][0][2]) for h in H); wh=abs(rest['LeftUpLeg'][0][0]-rest['RightUpLeg'][0][0])*K; wr=.090
zz=np.array([[h[f][0][2] for f in ('LeftFoot','RightFoot')] for h in H]); FIX={}
for i,f in enumerate(('LeftFoot','RightFoot')):
    st=[k for k in range(len(H)) if zz[k,i]<np.percentile(zz[:,i],35)]
    off=R.from_quat(t1['foot_'+'lr'[i]][4],scalar_first=True); E=[]
    for k in st:
        r=(H[k][f][1]*off); up=r.as_matrix()[2]; E.append(up)          # world up in foot axes
    up=np.mean(E,0); up/=np.linalg.norm(up); a=np.cross(up,[0,0,1]); FIX[f]=R.align_vectors([[0,0,1]],[up])[0].inv()
    for T in (g.rot_offsets1,g.rot_offsets2): T[f]=T[f]*FIX[f]
gap=np.mean([(h['LeftFoot'][0]-h['RightFoot'][0])[0] for h in H])*K; print('human feet apart, scaled: %.0f mm'%(gap*1000)); extra=(wr-gap)/2/K
Q=[];HP=[]
for h in H:
    x={}
    for n in cfg['human_scale_table']:
        p=h[n][0].copy(); s=1 if n[0]=='L' else -1
        if n!='Hips': p[0]+=s*(extra if 'Foot' in n else (wr-wh)/2/K)
        p[2]+=(.048/K)-zf
        x[n]=[p,h[n][1].as_quat(scalar_first=True)]
    hz_=(x['LeftUpLeg'][0][2]+x['RightUpLeg'][0][2])/2
    Q.append(g.retarget(x)); HP.append({k:v[0] for k,v in h.items()})
Q=np.array(Q)
for j in ARM: Q[:,m.jnt_qposadr[j]]=q0[m.jnt_qposadr[j]]
np.savez(outf,Q=Q,dt=Dt,names=[j['n'] for j in J],par=[j['p'] for j in J],HP=np.array([[h[j['n']] for j in J] for h in HP]),K=K)
v=np.linalg.norm(way[:2])/(len(H)*Dt); print('human speed %.0f cm/s, length %.1f s'%(v*100,len(H)*Dt))
# check
SO=[m.geom('sole_L').id,m.geom('sole_R').id]; C=[];S=[];Y=[]
LJ=['left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle_pitch','left_ankle_roll']; LJ+=[n.replace('left','right') for n in LJ]
ad=[m.joint(n).qposadr[0] for n in LJ]
for q in Q:
    d.qpos[:]=q; mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d); C.append(d.subtree_com[1].copy())
    S.append([[d.geom_xpos[k]+d.geom_xmat[k].reshape(3,3)@np.array([a*.038,b*.075,-.0025]) for a,b in((1,1),(1,-1),(-1,-1),(-1,1))] for k in SO])
C=np.array(C);S=np.array(S); err=[]
from scipy.signal import savgol_filter as sg
q=sg(Q[:,ad],15,3,axis=0); lim=[m.joint(n).range for n in LJ]; at=np.mean([((Q[:,a]<l[0]+.01)|(Q[:,a]>l[1]-.01)).mean() for a,l in zip(ad,lim)])
low=S[...,2].min(2); floor=np.percentile(low.min(1),20); stance=low<floor+.008
c=sg(C,21,3,axis=0); acc=sg(C,21,3,deriv=2,delta=Dt,axis=0); vel=np.abs(np.gradient(q,Dt,axis=0))
g2=R.from_quat(Q[:,3:7],scalar_first=True).as_euler('xyz',degrees=True)
print('per joint at limit %',{n:round(float(((Q[:,a]<l[0]+.01)|(Q[:,a]>l[1]-.01)).mean()*100)) for a,l,n in zip(ad,lim,LJ)},'com ahead of feet mm',round(1000*float((S.mean((1,2))-C)[:,1].mean())),'com side range',round(1000*float(np.ptp(C[:,0]))))
print('joints at their limit %.0f %% of the time, pelvis roll side to side %.1f deg, foot lift %.0f mm'%(at*100,np.ptp(g2[10:-10,1]),1000*(np.percentile(low,98)-floor)))
for s in (1,1.7,2.5,4):
    print('%.1f x slower: %.0f cm/s, peak hip pitch %.1f, knee %.1f, ankle %.1f rad/s'%(s,v*K*100/s,np.percentile(vel[:,[2,8]],98)/s,np.percentile(vel[:,[3,9]],98)/s,np.percentile(vel[:,[4,10]],98)/s))
