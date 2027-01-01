"""Lying on the back -> sitting -> both hands and feet -> one hand -> standing. Every step with real contacts and balance."""
import sys; sys.argv=['x']; exec(open('link.py').read().split("E_=np.load('r25.npz')")[0].replace('_a=sys.argv; ',''))
_con=con
def con(c):
    if c=='seat': P=pts(gi('pelvis_col')); return P[[P[:,2].argmin()]]
    if c=='back': P=pts(gi('torso_col')); return P[[P[:,2].argmin()]]
    return _con(c)
L=np.load('link.npz'); Q1=L['Q'][L['abc'][0]:]                      # from one hand and both feet (38 cm) up
r=np.load('r25.npz')['Q']; crab0=r[int(5.6*25)]
def lead(a,b,s): q=a+(b-a)*s; q[3:7]=Slerp([0,1],R.from_quat([a[3:7],b[3:7]],scalar_first=True))(s).as_quat(scalar_first=True); return q
def go(p,A,C,anchor,n,name):
    """from pose p backwards towards A, contacts C(s)"""
    B=p.copy(); out=[]; cost=[]
    for s in np.linspace(0,1,n+1)[1:]: p,c=solve(lead(B,A,s),C(s),anchor,p); out.append(p); cost.append(c)
    S=np.array([hold(q)[:2] for q in out[::2]]); print(f'{name}: not held {100*((S[:,0]>1)|(S[:,1]>.6)).mean():.0f} %, highest share {S[:,0].max():.2f}, step {np.abs(np.diff(np.array([B]+out)[:,7:],axis=0)).max():.2f}, left over {max(cost):.2f} at {np.argmax(cost)/n:.2f}',flush=True); return p,out,((S[:,0]>1)|(S[:,1]>.6)).mean()+max(0,np.abs(np.diff(np.array([B]+out)[:,7:],axis=0)).max()-.2)+.1*min(max(cost),5)
best=None
FEET=('footL','toeR'); 
for turn in np.radians([-60,-30,0,30]):
  for first in (.25,.5,.75):
    p=Q1[0].copy(); anchor={}
    p,_c=solve(p,FEET+('handR',),anchor,p)
    crab=move(crab0[None].copy(),0,yaw(p)+turn,com(p))[0]
    p1,o1,s1=go(p,crab,lambda s:FEET+(('handR',) if s<first else ('handR','handL')),anchor,40,f'turn {np.degrees(turn):.0f} second hand at {first}: to both hands')
    if best is None or s1<best[0]: best=(s1,p1,o1,dict(anchor))
s1,p,o1,anchor=best
print('taken',round(s1,2))
top=[]
for low,lean in ((.0,.85),(.0,.7),(.0,.55)):                              # sitting: pelvis on the floor, knees up, hands behind, body leaning back by different amounts
    sit=p.copy(); d.qpos[:]=p; mujoco.mj_kinematics(m,d); sit[2]-=pts(gi('pelvis_col'))[:,2].min(); 
    X=d.xmat[m.body('pelvis').id].reshape(3,3); now=np.arccos(np.clip(X[2,2],-1,1)); ax=np.cross([0,0,1],X[:,2]); ax/=np.linalg.norm(ax); sit[3:7]=(R.from_rotvec(ax*(np.arccos(lean)-now))*R.from_quat(p[3:7],scalar_first=True)).as_quat(scalar_first=True)
    a2=dict(anchor); q,o2,s2=go(p,sit,lambda s:FEET+('handR','handL')+(('seat',) if s>.8 else ()),a2,36,f'to sitting, lean {lean}'); top.append((s2,q,o2,a2))
s2,p,o2,anchor=min(top,key=lambda t:t[0])
bk,_=r_back=env.Robot().drop('back'); bk=move(bk[None].copy(),0,yaw(p),com(p))[0]
top=[]
for free in (.3,.6,.9):
    a3=dict(anchor); q,o3,s3=go(p,bk,lambda s:('seat',)+(FEET if s<.5 else ())+(('handR','handL') if s<free else ())+(('back',) if s>.92 else ()),a3,44,f'to lying on the back, hands until {free}'); top.append((s3,q,o3))
s3,p,o3=min(top,key=lambda t:t[0])
Q=np.vstack([[p]*6,o3[::-1],o2[::-1],o1[::-1],Q1]); n=[6+len(o3),6+len(o3)+len(o2),6+len(o3)+len(o2)+len(o1)]
np.savez('back.npz',Q=Q,fps=25.,abc=n); print('sitting at %.1f, both hands %.1f, one hand %.1f s'%tuple(k/25 for k in n))
for k in range(0,n[2]+4,4):
    h=hold(Q[k]); print('%5.2f torso %.0f up %.2f share %.2f out %.1f %s %s'%(k/25,100*d.geom_xpos[gi('torso_col')][2],d.xmat[m.body('pelvis').id].reshape(3,3)[2,2],*h[:3],' '.join(sorted(h[3]))))
