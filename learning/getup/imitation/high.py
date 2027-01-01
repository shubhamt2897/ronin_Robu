"""Slow and balanced to the end: hand off the floor, straighten up, weight onto the left foot, right foot beside it, stand."""
import sys; sys.argv=['x']; exec(open('link4.py').read().split("E_=np.load('r25.npz')")[0].replace('_a=sys.argv; ',''))
bk=np.load(f'c{os.environ["C"]}_b.npz')['Q']; J=np.abs(np.diff(bk[:,7:],axis=0)).max(1)
def lead(a,b,s): q=a+(b-a)*s; q[3:7]=Slerp([0,1],R.from_quat([a[3:7],b[3:7]],scalar_first=True))(s).as_quat(scalar_first=True); return q
def hand(q): d.qpos[:]=q; mujoco.mj_kinematics(m,d); return con('handR')[0,2]
z=np.array([hand(q) for q in bk]); tor=[]
for q in bk: d.qpos[:]=q; mujoco.mj_kinematics(m,d); tor.append(d.geom_xpos[gi('torso_col')][2])
tor=np.array(tor); last=np.nonzero(z<.006)[0].max(); hk=len(bk)-1; print('hand leaves at frame',last,'torso %.2f'%tor[last],'| half kneel at',hk,'torso %.2f'%tor[hk],'| all',len(bk))
def path(p,B,C,anchor,n,name,tight=1.):
    global W
    A=p.copy(); out=[];cost=[]; W0=W.copy(); W=W*tight
    for s in np.linspace(0,1,n+1)[1:]: p,c=solve(lead(A,B,s),C,anchor,p); out.append(p); cost.append(c)
    W=W0; S=np.array([hold(q)[:2] for q in out[::3]]); print(f'{name}: not held {100*((S[:,0]>1)|(S[:,1]>.6)).mean():.0f} %, share {S[:,0].max():.2f}, out of balance {S[:,1].max():.1f}, step {np.abs(np.diff(np.array([A]+out)[:,7:],axis=0)).max():.2f}, left over {max(cost):.2f}',flush=True); return p,out
anchor={}; p,_=solve(bk[last],('footL','toeR','handR'),anchor,bk[last].copy()); anchor.pop('handR',None)
p,o1=path(p,bk[hk],('footL','toeR'),anchor,60,'hand off, straighten up',1.5)
# standing pose of the robot, left foot where it is
st=bk[-1].copy(); st[7:]=0
for i in range(m.nu):
    if m.actuator_trntype[i]==0: st[m.jnt_qposadr[m.actuator_trnid[i,0]]]=r.stand[i]
sh=np.load('/home/claude/ronin/learning/learning_v2/stand_humanoid.npz'); d.qpos[:]=st
for n_ in ('ankle_pitch','ankle_roll'): 
    for s_ in ('left_','right_'): st[m.jnt_qposadr[an(s_+n_)]]=0
hp=st[m.jnt_qposadr[an('left_hip_pitch')]]; kn=st[m.jnt_qposadr[an('left_knee')]]; st[m.jnt_qposadr[an('left_ankle_pitch')]]=-(hp+kn); st[m.jnt_qposadr[an('right_ankle_pitch')]]=(hp+kn)
d.qpos[:]=p; mujoco.mj_kinematics(m,d); X=d.geom_xmat[gi('sole_L')].reshape(3,3); yl=np.arctan2(-X[1,1],-X[0,1]); fl=d.geom_xpos[gi('sole_L')].copy()
st[3:7]=R.from_euler('z',yl+np.pi/2).as_quat(scalar_first=True); st[:3]=0; d.qpos[:]=st; mujoco.mj_kinematics(m,d); st[:3]+=fl-d.geom_xpos[gi('sole_L')]; d.qpos[:]=st; mujoco.mj_kinematics(m,d); st[2]-=min(pts(g)[:,2].min() for g in GE); h=hold(st); print('standing pose: share %.2f, out of balance %.2f, on the floor %s'%(h[0],h[1],h[3]))
# weight over the left foot, toe of the right foot still down
over=p.copy(); A2=dict(anchor); _hull=None
def one(p,B,C,anchor,n,name,up=None,tight=1.):
    return path(p,B,C,anchor,n,name,tight)
sup=['footL']; con0=con
mid_=lead(p,st,.45)
def solve1(q,C,anchor,p,lift,xy=None):
    """like solve, but only the left foot counts for the balance; the right foot is guided"""
    global base,rq,miss
    old=miss
    def miss(x,C_,an_,tgt,prev):
        e=old(x,C_,an_,tgt,prev); P=con0('footR'); extra=[(P[:,2].min()-lift)*40]
        if xy is not None: extra+=list((d.geom_xpos[gi('sole_R')][:2]-xy)*20)
        if lift==0: extra+=list(d.geom_xmat[gi('sole_R')].reshape(3,3)[2,:2]*3)
        return np.r_[e,extra]
    try: o=solve(q,C,anchor,p)
    finally: miss=old
    return o
d.qpos[:]=st; mujoco.mj_kinematics(m,d); r_end=d.geom_xpos[gi('sole_R')][:2].copy(); d.qpos[:]=p; mujoco.mj_kinematics(m,d); r_beg=d.geom_xpos[gi('sole_R')][:2].copy()
A=p.copy(); out=[];cost=[]; a1={'footL':anchor['footL']}
N1,N2,N3,N4=35,45,12,35
for i in range(N1): s=(i+1)/N1; p,c=solve1(lead(A,st,.25*s),('footL',),a1,p,0.0 if False else .0+0*s,r_beg) if False else solve(lead(A,st,.25*s),('footL','toeR') if s<.6 else ('footL',),a1 if s>=.6 else anchor,p); out.append(p); cost.append(c)
for i in range(N2): s=(i+1)/N2; e=s*s*(3-2*s); p,c=solve1(lead(A,st,.25+.6*e),('footL',),a1,p,.012*np.sin(np.pi*min(1,s*1.0))+.002,r_beg+(r_end-r_beg)*e); out.append(p); cost.append(c)
for i in range(N3): s=(i+1)/N3; p,c=solve1(lead(A,st,.85+.05*s),('footL',),a1,p,.002*(1-s),r_end); out.append(p); cost.append(c)
a3={'footL':a1['footL']}
for i in range(N4): s=(i+1)/N4; p,c=solve(lead(A,st,.9+.1*s),('footL','footR'),a3,p); out.append(p); cost.append(c)
end=out[-1]
for s in np.linspace(0,1,15)[1:]: out.append(lead(end,st,s))
S=np.array([hold(q)[:2] for q in out[::3]]); print('foot in, stand: not held %.0f %%, share %.2f, out of balance %.1f, step %.2f, left over'%(100*((S[:,0]>1)|(S[:,1]>.6)).mean(),S[:,0].max(),S[:,1].max(),np.abs(np.diff(np.array([A]+out)[:,7:],axis=0)).max()),np.round(cost[::8],2)); print('out of balance by moment',S[:,1].round(1),'share',S[:,0].round(2))
Q=np.vstack([bk[:last+1],o1,out,[st]*10]); np.savez(f'c{os.environ["C"]}_c.npz',Q=Q,fps=25.,abc=[last,last+len(o1),len(Q)])

from margin import margin
def mar(q,both):
    d.qpos[:]=q; mujoco.mj_forward(m,d); F=np.vstack([p_ for g in('sole_L','sole_R') for p_ in [x[None] for x in pts(gi(g)) if x[2]<.006]] or [np.zeros((1,3))]); return margin(F,d.subtree_com[1])
M=np.array([mar(q,1) for q in o1+out]); H=np.array([hold(q)[:2] for q in Q[::3]]); J=np.abs(np.diff(Q[:,7:],axis=0)).max()
print('RESULT',os.environ['C'],'reserve after the hand is off: smallest %.1f, usual %.1f cm | at one hand %.1f | not held %.0f %% | biggest step %.2f'%(M.min(),np.median(M),mar(bk[last],1),100*((H[:,0]>1)|(H[:,1]>.6)).mean(),J))
