"""Fits a recording of a person getting up to Ronin (whole body), then asks for every pose: which share of the full servo torque holds it?"""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup'); sys.path.insert(0,'/home/claude/imit')
import numpy as np, mujoco
from scipy.optimize import least_squares, linprog
from scipy.spatial.transform import Rotation as R
from scipy.signal import savgol_filter
import env
from human import bvh,fk
clip,FPS=sys.argv[1],25
r=env.Robot(); m,d=r.m,r.d
J,D,dt=bvh(f'/home/claude/mocap/cmu-mocap/data/{clip[:3]}/{clip}.bvh'); D=D[1:][::max(1,round(1/FPS/dt))]; T=len(D)
P,_=fk(J,D); n=[j['n'] for j in J]; p=lambda k:P[:,n.index(k)]
seg=lambda a,b:np.median(np.linalg.norm(p(a)-p(b),axis=1))
leg=(seg('LeftUpLeg','LeftLeg')+seg('LeftLeg','LeftFoot')); arm=seg('LeftArm','LeftForeArm')+seg('LeftForeArm','LeftHand')
mujoco.mj_resetData(m,d)
for i in range(m.nu):
    if m.actuator_trntype[i]==0: d.qpos[m.jnt_qposadr[m.actuator_trnid[i,0]]]=r.stand[i]
mujoco.mj_forward(m,d); base=d.qpos.copy()
an=lambda s:m.joint(s).id
hz=lambda s:d.xanchor[an(s)]
rl=np.linalg.norm(hz('left_hip_pitch')-hz('left_knee'))+np.linalg.norm(hz('left_knee')-hz('left_ankle_pitch'))
hg={'left':m.geom('hand_l_col').id,'right':m.geom('hand_r_col').id}; sg={'left':m.geom('sole_L').id,'right':m.geom('sole_R').id}
ra=np.linalg.norm(hz('left_shoulder_lift')-hz('left_elbow_flex'))+np.linalg.norm(hz('left_elbow_flex')-hz('left_wrist_flex'))+np.linalg.norm(hz('left_wrist_flex')-d.geom_xpos[hg['left']])
K,KA=rl/leg,ra/arm
st=p('Head')[:,2]>np.percentile(p('Head')[:,2],90); za=np.median(np.minimum(p('LeftFoot')[st,2],p('RightFoot')[st,2]))
def mp(k): x=p(k)*K; x[:,2]=.046+K*(p(k)[:,2]-za); return x
hips=(mp('LeftUpLeg')+mp('RightUpLeg'))/2; side=p('LeftUpLeg')-p('RightUpLeg'); side/=np.linalg.norm(side,axis=1)[:,None]
sh=(p('LeftArm')+p('RightArm'))/2-(p('LeftUpLeg')+p('RightUpLeg'))/2; up=sh-(sh*side).sum(1)[:,None]*side; up/=np.linalg.norm(up,axis=1)[:,None]
B=R.from_matrix(np.stack([side,np.cross(up,side),up],2))
NM=[f'{s}_{j}' for s in('left','right') for j in('hip_yaw','hip_roll','hip_pitch','knee','ankle_pitch','ankle_roll','shoulder_pan','shoulder_lift','elbow_flex','wrist_flex')]
I=np.array([m.jnt_qposadr[an(k)] for k in NM]); lo,hi=m.jnt_range[[an(k) for k in NM]].T
GE=[g for g in range(m.ngeom) if m.geom_bodyid[g]>0 and m.geom_contype[g]]
def pts(g):
    X,x,s=d.geom_xmat[g].reshape(3,3),d.geom_xpos[g],m.geom_size[g]
    if m.geom_type[g]==6: return [(x+X@(s*np.array(c))) for c in np.array(np.meshgrid([-1,1],[-1,1],[-1,1])).T.reshape(-1,3)]
    return [x+X[:,2]*s[1]*e-np.array([0,0,s[0]]) for e in(-1,1)]
def put(x):
    d.qpos[:]=base; d.qpos[:3]=x[:3]; d.qpos[3:7]=R.from_rotvec(x[3:6]).as_quat(scalar_first=True); d.qpos[I]=x[6:]; mujoco.mj_kinematics(m,d)
tg={}
for s,L,w in(('left','Left',1),('right','Right',-1)):
    off=side*np.array([1,1,0])*w*(.045-K*seg('LeftUpLeg','RightUpLeg')/2)
    tg[s]=dict(knee=mp(L+'Leg')+off,ank=mp(L+'Foot')+off,toe=mp(L+'ToeBase')-mp(L+'Foot'),el=(p(L+'ForeArm')-p(L+'Arm'))*KA,ha=(p(L+'Hand')-p(L+'Arm'))*KA,haz=.0+K*(p(L+'Hand')[:,2]-za)+.046)
up_h=mp('LeftUpLeg')
def miss(x,t,prev,w):
    put(x); e=[(( d.xanchor[an('left_hip_pitch')]+d.xanchor[an('right_hip_pitch')])/2-hips[t])*8]
    e.append((B[t].inv()*R.from_quat(d.qpos[3:7],scalar_first=True)).as_rotvec()*.6)
    for s in tg:
        q=tg[s]; e.append((d.xanchor[an(s+'_knee')]-q['knee'][t])*10); e.append((d.xanchor[an(s+'_ankle_pitch')]-q['ank'][t])*14)
        f=-d.geom_xmat[sg[s]].reshape(3,3)[:,1]; v=q['toe'][t]/np.linalg.norm(q['toe'][t]); e.append((f-v)*.25)
        if q['ank'][t][2]<.065: e.append((d.geom_xmat[sg[s]].reshape(3,3)[2,:2])*(1.0 if q['toe'][t][2]>-.05 else .2))
        else: e.append(np.zeros(2))
        S=d.xanchor[an(s+'_shoulder_lift')]; h=d.geom_xpos[hg[s]]; e.append((d.xanchor[an(s+'_elbow_flex')]-S-q['el'][t])*4); a=(h-S-q['ha'][t])*8; e.append(a)
        e.append([(h[2]-max(q['haz'][t],.028))*(12 if q['haz'][t]<.10 else 0)])
    z=np.array([min(c[2] for c in pts(g)) for g in GE]); e.append(np.minimum(z,0)*60)
    e.append((x-prev)*w); return np.concatenate(e)
x=np.r_[hips[0],B[0].as_rotvec(),np.clip(base[I],lo+.02,hi-.02)]; X=[]; low=np.r_[-9*np.ones(3),-20*np.ones(3),lo]; hig=np.r_[9*np.ones(3),20*np.ones(3),hi]
W=np.r_[0,0,0,.05*np.ones(3),.12*np.ones(20)]
for t in range(T):
    if t==0:
        best=None
        for k in range(6):
            x0=x.copy(); x0[6:]=np.clip(x0[6:]+np.random.default_rng(k).normal(0,.5,20)*(k>0),lo+.02,hi-.02); s=least_squares(miss,x0,bounds=(low,hig),args=(0,x0,W*.1),max_nfev=60)
            if best is None or s.cost<best.cost: best=s
        x=best.x
    else:
        rv=R.from_rotvec(x[3:6]); x=x.copy(); prv=x.copy(); prv[3:6]=R.from_rotvec(x[3:6]).as_rotvec(); x[3:6]=prv[3:6]; x[6:]=np.clip(x[6:],lo+1e-4,hi-1e-4)
        x=least_squares(miss,x,bounds=(low,hig),args=(t,prv,W),max_nfev=15).x
    X.append(x)
Q=[]
for x in X: put(x); Q.append(d.qpos.copy())
Q=np.array(Q)
for k in range(1,T):
    if Q[k,3:7]@Q[k-1,3:7]<0: Q[k,3:7]*=-1
Q=savgol_filter(Q,9,2,axis=0); Q[:,3:7]/=np.linalg.norm(Q[:,3:7],axis=1)[:,None]
# lowest point on the floor
for k in range(T):
    d.qpos[:]=Q[k]; mujoco.mj_kinematics(m,d); Q[k,2]-=min(min(c[2] for c in pts(g)) for g in GE)
# torque of every pose, held still
lim=m.actuator_forcerange[:,1]; jaw=[m.jnt_dofadr[j] for j in range(m.njnt) if 'jaw' in m.joint(j).name or 'grip' in m.joint(j).name]
use=[i for i in range(m.nv) if i not in jaw]; act=[i for i in range(m.nu) if 'grip' not in m.actuator(i).name]
def hold(q,mu=.8,near=.008):
    d.qpos[:]=q; d.qvel[:]=0; mujoco.mj_forward(m,d); g0=d.qfrc_bias.copy()
    M=np.zeros((m.nu,m.nv)); mujoco.mju_sparse2dense(M,d.actuator_moment,d.moment_rownnz,d.moment_rowadr,d.moment_colind)
    C=[];who=[]
    for g in GE:
        for c in pts(g):
            if c[2]<near:
                Jp=np.zeros((3,m.nv)); mujoco.mj_jac(m,d,Jp,None,c,m.geom_bodyid[g]); who.append(m.geom(g).name)
                C+=[Jp.T@np.array(v) for v in((mu,0,1),(-mu,0,1),(0,mu,1),(0,-mu,1))]
    C=np.array(C).T.reshape(m.nv,-1)[use]; U=M[act].T[use]; nc,nu=C.shape[1],len(act)
    # variables: forces, torques, slack of the 6 root rows +/-, share
    A=np.hstack([C,U,np.vstack([np.eye(6),np.zeros((len(use)-6,6))]),-np.vstack([np.eye(6),np.zeros((len(use)-6,6))]),np.zeros((len(use),1))])
    ub=np.zeros((2*nu,A.shape[1])); ub[:nu,nc:nc+nu]=np.eye(nu); ub[nu:,nc:nc+nu]=-np.eye(nu); ub[:,-1]=-np.r_[lim[act],lim[act]]
    c=np.r_[np.zeros(nc+nu),1*np.ones(3),20*np.ones(3),1*np.ones(3),20*np.ones(3),1.]
    s=linprog(c,A_ub=ub,b_ub=np.zeros(2*nu),A_eq=A,b_eq=g0[use],bounds=[(0,None)]*nc+[(None,None)]*nu+[(0,None)]*13)
    if s.status!=0: return np.nan,np.nan,'',set(who)
    sl=s.x[nc+nu:-1]; u=np.abs(s.x[nc:nc+nu])/lim[act]
    return s.x[-1],np.abs(sl[3:6]-sl[9:12]).sum()+.0*sl[0],m.actuator(act[int(u.argmax())]).name,set(who)
H=[hold(q) for q in Q]; share=np.array([h[0] for h in H]); slip=np.array([h[1] for h in H])
hd=np.array([0.]*T); tor=[]
for k in range(T): d.qpos[:]=Q[k]; mujoco.mj_kinematics(m,d); hd[k]=d.xpos[r.head][2]; tor.append(d.geom_xpos[m.geom('torso_col').id][2])
at=((Q[:,I]<lo+.02)|(Q[:,I]>hi-.02)).mean(0)
np.savez(f'{clip}.npz',Q=Q,fps=FPS,share=share,slip=slip,HP=P*K+np.array([0,0,.046-K*za]),names=n,par=[j['p'] for j in J],torso=tor,who=[' '.join(sorted(h[3])) for h in H],strong=[h[2] for h in H])
print(clip,'%.1f s'%(T/FPS),'scale %.2f arm %.2f'%(K,KA))
print(' time  torso  share  out of balance Nm  strongest  on the floor')
for k in range(0,T,max(1,T//22)): print('%5.1f %4.0f cm  %5.2f  %5.2f  %-22s %s'%(k/FPS,tor[k]*100,share[k],slip[k],H[k][2],' '.join(sorted(H[k][3])).replace('_col','')))
print(' joints at limit > 20 %:',{a:round(b,2) for a,b in zip(NM,at) if b>.2})
