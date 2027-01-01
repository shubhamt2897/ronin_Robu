"""First part (recording 139_18: lying on the side, up on one hand, feet under the body) joined to the stand-up r25."""
import sys
_a=sys.argv; sys.argv=['x']; src_=open('balance4.py').read().split("if __name__")[0]; exec(src_)
NAMES=[m.joint(j).name for j in range(m.njnt)]
def mirror(Q):
    M=Q.copy(); M[:,0]*=-1; M[:,5]*=-1; M[:,6]*=-1
    for j in range(1,m.njnt):
        a=NAMES[j]; b=a.replace('left','right') if 'left' in a else a.replace('right','left'); s=1. if a=='neck_tilt' or 'jaw' in a else -1.
        if 'jaw' in a: b=a[:-2] if a.endswith('_r') else a+'_r'
        M[:,m.jnt_qposadr[an(b)]]=s*Q[:,m.jnt_qposadr[j]]
    return M
yaw=lambda q:(lambda v:np.arctan2(v[1],v[0]))(R.from_quat(q[3:7],scalar_first=True).apply([0,-1,0]))
def com(q): d.qpos[:]=q; mujoco.mj_forward(m,d); return d.subtree_com[1][:2].copy()
def move(Q,k,yw,c):          # turns and shifts a whole movement so that frame k has this heading and this weight position
    Q=Q.copy(); r=R.from_euler('z',yw-yaw(Q[k])); o=com(Q[k]); Q[:,:2]=r.apply(np.c_[Q[:,:2]-o,np.zeros(len(Q))])[:,:2]; Q[:,3:7]=(r*R.from_quat(Q[:,3:7],scalar_first=True)).as_quat(scalar_first=True); Q[:,:2]+=np.array(c)-com(Q[k]); return Q
E_=np.load('r25.npz')['Q']; kb=int(6.2*25); E_=E_[kb:]; best=None
P_=mirror(np.load('139_18.npz')['Q']); q=P_[70].copy(); d.qpos[:]=q; mujoco.mj_forward(m,d); print('mirror check, lowest points mm:',np.round(1000*min(pts(g)[:,2].min() for g in GE),1),'hand R height %.3f'%con('handR')[0,2])
for t_end in (2.9,3.1):
  for turn in np.radians([-60,-30,0,30,60]):
    for order in (0,1):
        k=int(t_end*25); P=move(P_,k,yaw(E_[0])+turn,com(E_[0])); A0=P[k].copy(); B0=E_[0].copy(); anchor={}; p=E_[0].copy(); d.qpos[:]=p; mujoco.mj_kinematics(m,d)
        feet=('footL','toeR') if order==0 else ('footL','footR'); back=[]; cost=[]
        for s in np.linspace(1,0,46):
            p,c=solve(mixp(s),feet+('handR',),anchor,p); back.append(p); cost.append(c)
        # and further back along the recording with the hand and the feet staying where they are
        for j in range(k-1,int(2.3*25),-1):
            p,c=solve(P[j],('toeL','toeR','handR') if j<int(2.6*25) else feet+('handR',),anchor,p); back.append(p); cost.append(c)
        S=np.array([hold(q)[:2] for q in back[::3]]); hard=((S[:,0]>1)|(S[:,1]>.6)).mean(); J=np.abs(np.diff(np.array(back)[:,7:],axis=0)).max()
        sc=hard+max(0,J-.3); print(f'end {t_end} turn {np.degrees(turn):.0f} feet {order}: not held {hard*100:.0f} %, highest share {S[:,0].max():.2f}, biggest step {J:.2f}, left over {max(cost):.2f}',flush=True)
        if best is None or sc<best[0]: best=(sc,np.array(back[::-1]),P[:int(2.3*25)+1],t_end,turn,order)
sc,mid,pre,*w=best; print('best',sc,w)
j=len(pre)-1; pre=move(pre,j,yaw(mid[0]),com(mid[0])); Q=np.vstack([pre,mid,E_]); np.savez('link.npz',Q=Q,fps=25.,abc=[len(pre),len(pre)+len(mid),0])
for k in range(0,len(pre)+len(mid)+8,4):
    h=hold(Q[k]); print('%5.2f torso %.0f up %.2f share %.2f out %.1f %s %s'%(k/25,100*d.geom_xpos[gi('torso_col')][2],d.xmat[m.body('pelvis').id].reshape(3,3)[2,2],*h[:3],' '.join(sorted(h[3]))))
