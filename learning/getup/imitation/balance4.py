"""Repairs the fitted movement: hands, knees and feet really on the floor, and the weight always above them. balance.py IN OUT"""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np, mujoco, env, os
SH_=float(os.environ.get('SH','.5'))
from scipy.optimize import least_squares, linprog, nnls
from scipy.spatial.transform import Rotation as R
from scipy.signal import savgol_filter
src='mix'; z=np.load(src+'.npz'); Q0=z['Q']; fps=float(z['fps']); r=env.Robot(); m,d=r.m,r.d; an=lambda s:m.joint(s).id; gi=lambda s:m.geom(s).id
NM=[f'{s}_{j}' for s in('left','right') for j in('hip_yaw','hip_roll','hip_pitch','knee','ankle_pitch','ankle_roll','shoulder_pan','shoulder_lift','elbow_flex','wrist_flex')]
I=np.array([m.jnt_qposadr[an(k)] for k in NM]); lo,hi=m.jnt_range[[an(k) for k in NM]].T; GE=[g for g in range(m.ngeom) if m.geom_bodyid[g]>0 and m.geom_contype[g]]
def pts(g):
    X,x,s=d.geom_xmat[g].reshape(3,3),d.geom_xpos[g],m.geom_size[g]
    if m.geom_type[g]==6: return x+(np.array(np.meshgrid([-1,1],[-1,1],[-1,1])).T.reshape(-1,3)*s)@X.T
    return np.array([x+X[:,2]*s[1]*e-[0,0,s[0]] for e in(-1,1)])
def con(c):
    s,b=('left','L') if c[-1]=='L' else('right','R'); l=b.lower()
    if c[:-1]=='hand': P=pts(gi(f'hand_{l}_col')); return P[[P[:,2].argmin()]]
    if c[:-1]=='knee': P=pts(gi(f'shin_{l}_col')); k=d.xanchor[an(s+'_knee')]; return P[[np.linalg.norm(P-k,axis=1).argmin()]]
    g=gi('sole_'+b); X,x,h=d.geom_xmat[g].reshape(3,3),d.geom_xpos[g],m.geom_size[g]; y=[-1] if c[:-1]=='toe' else[-1,1]
    return np.array([x+X@(h*[a,e,-1]) for a in(-1,1) for e in y])
#            until: what carries the weight
PLAN=[(6.0,()),(7.1,('handL','handR','kneeL','kneeR')),(8.1,('handL','handR','kneeR')),(9.0,('footL','kneeR','handR','handL')),(9.5,('footL','toeR','handR')),(10.4,('footL','toeR'))]
def put(x): d.qpos[:]=base; d.qpos[:3]=x[:3]; d.qpos[3:7]=(R.from_rotvec(x[3:6])*rq).as_quat(scalar_first=True); d.qpos[I]=x[6:]; mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d)
W=np.r_[4*np.ones(2),7,.7*np.ones(3),np.tile([.15,.15,.35,.35,.1,.1,.08,.08,.08,.04],2)]
def miss(x,C,anchor,tgt,prev):
    put(x); e=[W*(x-tgt),(x-prev)*np.r_[6*np.ones(3),1.5*np.ones(3),.5*np.ones(20)]]; S=[]
    for c in C:
        P=con(c); S.append(P); e.append(P[:,2]*40)
        if c in anchor: e.append((P[:,:2]-anchor[c]).ravel()*20)
    e.append(np.minimum([pts(g)[:,2].min() for g in GE],0)*60)
    if S:
        S=np.vstack(S)[:,:2]; c=d.subtree_com[1][:2]; mid=S.mean(0); S=mid+(S-mid)*SH_; A=np.vstack([S.T,np.ones(len(S))*5]); l,_=nnls(A,np.r_[c,5]); e.append((S.T@l-c)*40)
    else: e.append(np.zeros(2))
    return np.concatenate([np.ravel(v) for v in e])
from scipy.spatial.transform import Slerp
lim=m.actuator_forcerange[:,1]; jaw=[m.jnt_dofadr[j] for j in range(m.njnt) if 'jaw' in m.joint(j).name or 'grip' in m.joint(j).name]; use=[i for i in range(m.nv) if i not in jaw]; act=[i for i in range(m.nu) if 'grip' not in m.actuator(i).name]
def hold(q,mu=.8,near=.010):
    d.qpos[:]=q; d.qvel[:]=0; mujoco.mj_forward(m,d); g0=d.qfrc_bias.copy(); M=np.zeros((m.nu,m.nv)); mujoco.mju_sparse2dense(M,d.actuator_moment,d.moment_rownnz,d.moment_rowadr,d.moment_colind); C=[];who=set()
    for g in GE:
        for c in pts(g):
            if c[2]<near: Jp=np.zeros((3,m.nv)); mujoco.mj_jac(m,d,Jp,None,c,m.geom_bodyid[g]); who.add(m.geom(g).name.replace('_col','')); C+=[Jp.T@np.array(v) for v in((mu,0,1),(-mu,0,1),(0,mu,1),(0,-mu,1))]
    C=np.array(C).T[use]; U=M[act].T[use]; nc,nu=C.shape[1],len(act); E=np.vstack([np.eye(6),np.zeros((len(use)-6,6))]); A=np.hstack([C,U,E,-E,np.zeros((len(use),1))]); ub=np.zeros((2*nu,A.shape[1])); ub[:nu,nc:nc+nu]=np.eye(nu); ub[nu:,nc:nc+nu]=-np.eye(nu); ub[:,-1]=-np.r_[lim[act],lim[act]]
    s=linprog(np.r_[np.zeros(nc+nu),np.tile([1,1,1,20,20,20.],2),1.],A_ub=ub,b_ub=np.zeros(2*nu),A_eq=A,b_eq=g0[use],bounds=[(0,None)]*nc+[(None,None)]*nu+[(0,None)]*13); sl=s.x[nc+nu:-1]; u=np.abs(s.x[nc:nc+nu])/lim[act]; return s.x[-1],np.abs(sl[3:6]-sl[9:12]).sum(),m.actuator(act[int(u.argmax())]).name,who
def mixp(s):
    q=A0+(B0-A0)*s; q[3:7]=Slerp([0,1],R.from_quat([A0[3:7],B0[3:7]],scalar_first=True))(np.clip(s,0,1)).as_quat(scalar_first=True); return q
def solve(q,C,anchor,p,free=1.):
    global base,rq
    base=q.copy(); rq=R.from_quat(q[3:7],scalar_first=True); tgt=np.r_[q[:3],0,0,0,q[I]]; pv=tgt.copy() if p is None else np.r_[p[:3],(R.from_quat(p[3:7],scalar_first=True)*rq.inv()).as_rotvec(),p[I]]
    if p is not None: tgt[:2]=p[:2]
    s=least_squares(miss,np.r_[pv[:6],pv[6:].clip(lo+1e-4,hi-1e-4)],bounds=(np.r_[-9*np.ones(6),lo],np.r_[9*np.ones(6),hi]),args=(C,anchor,tgt,pv),max_nfev=60); put(s.x)
    for k in C:
        P=con(k)
        if k not in anchor and np.abs(P[:,2]).max()<.004: anchor[k]=P[:,:2].copy()
    for a_,b_ in(('footL','toeL'),('footR','toeR')):
        if a_ in anchor and b_ not in anchor: anchor[b_]=anchor[a_][[0,2]]
    for k in list(anchor):
        if (k=='toeL' and 'footL' in C) or (k=='toeR' and 'footR' in C): continue
        if k not in C: del anchor[k]
    return d.qpos.copy(),s.cost

def make(bq,H,FR):
    """The whole movement around one bridge pose bq: hand H still on the floor, weight already over the feet."""
    global A0,B0
    O='handL' if H=='handR' else 'handR'; yaw=lambda q:(lambda f:np.arctan2(f[1],f[0]))(R.from_quat(q[3:7],scalar_first=True).apply([0,-1,0]))
    A0=Q0[int(7.6*fps)].copy(); B0=bq.copy(); r_=R.from_euler('z',yaw(A0)-yaw(B0)); B0[3:7]=(r_*R.from_quat(B0[3:7],scalar_first=True)).as_quat(scalar_first=True); d.qpos[:]=A0; mujoco.mj_forward(m,d); ca=d.subtree_com[1].copy(); d.qpos[:]=B0; mujoco.mj_forward(m,d); B0[:2]+=ca[:2]-d.subtree_com[1][:2]
    STEP=[(.9,('footL',FR,H)),(.7,('toeL',FR,H)),(.6,('toeL',FR,H,O)),(.38,('toeR',H,O)),(.2,('toeR','kneeR',H,O)),(-1,('kneeR','kneeL',H,O))]
    n=70; back=[]; p=None; anchor={}; cost=[]
    for s in np.linspace(1,0,n):
        C=next(c for u,c in STEP if s>=u); p,k=solve(mixp(s),C,anchor,p); back.append(p); cost.append(k)
    mid=np.array(back[::-1]); a0,a1=int(5.4*fps),int(7.6*fps); pre=Q0[a0:a1].copy(); K=len(pre)
    dy=(R.from_quat(mid[0,3:7],scalar_first=True)*R.from_quat(Q0[a1,3:7],scalar_first=True).inv())
    for i in range(K): pre[i,3:7]=(R.from_rotvec(dy.as_rotvec()*(i/K))*R.from_quat(pre[i,3:7],scalar_first=True)).as_quat(scalar_first=True); pre[i,:2]+=mid[0,:2]-Q0[a1,:2]; pre[i,I]+=(mid[0,I]-Q0[a1,I])*(i/K); pre[i,2]+=(mid[0,2]-Q0[a1,2])*(i/K)
    an2={}; p=mid[0]
    for i in range(K-1,-1,-1):
        if i/fps<.7: break
        p,k=solve(pre[i],('kneeR',H,O),an2,p); pre[i]=p
        if i==K-1: print('kneeling joined',round(k,2))
    pre[:i+1,:2]+=pre[i+1,:2]-pre[i,:2]
    first=Q0[int(3.5*fps):a0].copy(); first[:,:2]+=pre[0,:2]-Q0[a0,:2]
    # from the lunge up: hand off the floor, then the half kneel Ronin can stand up from
    hk=Q0[int(10.25*fps)].copy(); up=[]; anchor={}; p=mid[-1]
    for i,s in enumerate(np.linspace(0,1,45)):
        s=s*s*(3-2*s); q=mid[-1]+(hk-mid[-1])*s; q[3:7]=Slerp([0,1],R.from_quat([mid[-1,3:7],hk[3:7]],scalar_first=True))(s).as_quat(scalar_first=True); p,k=solve(q,('footL','toeR',H) if s<.12 else ('footL','toeR'),anchor,p); up.append(p)
    end=Q0[int(10.4*fps):].copy(); end[:,:2]+=up[-1][:2]-end[0,:2]
    Q=[*first,*pre,*mid,*up,*end]; T0=len(first)/fps
    Q=np.array(Q)
    for k in range(1,len(Q)):
        if Q[k,3:7]@Q[k-1,3:7]<0: Q[k,3:7]*=-1
    Q=savgol_filter(Q,7,2,axis=0); Q[:,3:7]/=np.linalg.norm(Q[:,3:7],axis=1)[:,None]
    for q in Q: d.qpos[:]=q; mujoco.mj_kinematics(m,d); q[2]-=min(pts(g)[:,2].min() for g in GE)
    return Q,len(first)+len(pre),len(first)+len(pre)+len(mid),len(first)+len(pre)+len(mid)+len(up)

if __name__=='__main__':
    import glob; part,parts=int(sys.argv[1]),int(sys.argv[2]); C=[]
    for f in sorted(glob.glob('bridge_*.npz')):
        z_=np.load(f)
        for q,h,ft,sh in zip(z_['q'],z_['hand'],z_['feet'],z_['share']):
            if '+' in h: continue
            C.append((q,str(h),str(ft).split('+')[1],float(sh)))
    hk0=Q0[int(10.25*fps)]; C.sort(key=lambda c:np.abs(c[0][I]-hk0[I]).sum()); print(len(C),'bridge poses',flush=True)
    for i,(q,h,ft,sh) in enumerate(C[:40]):
        if i%parts!=part: continue
        try: Q,a,b,c=make(q,h,ft)
        except Exception as e: print(i,'error',repr(e)[:90],flush=True); continue
        S=np.array([hold(Q[k])[:2] for k in range(a-8,c+4,2)]); J=np.abs(np.diff(Q[a-8:c+4,7:],axis=0)).max(); hard=((S[:,0]>1.0)|(S[:,1]>.6)).mean()
        n1=(b-a+8)//2; sc=hard+max(0,J-.3)
        print(f'{i} {h} {ft}: score {sc:.2f} | not held {100*hard:.0f} % (step forward {100*((S[:n1,0]>1)|(S[:n1,1]>.6)).mean():.0f}, hand off to standing {100*((S[n1:,0]>1)|(S[n1:,1]>.6)).mean():.0f}) | jump {J:.2f} rad',flush=True)
        np.savez(f'ref_{i}.npz',Q=Q,fps=fps,abc=[a,b,c],score=sc)
