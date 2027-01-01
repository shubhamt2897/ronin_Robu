
import sys; sys.argv=['x']; exec(open('link4.py').read().split("E_=np.load('r25.npz')")[0].replace('_a=sys.argv; ',''))
from margin import margin
old=np.load('back.npz')['Q']; hk=old[244]; C=[]
for f in ('safe_10.npz','safe_11.npz'):
    z=np.load(f)
    for q,h,sh,ha in zip(z['q'],z['h'],z['share'],z['hand']):
        if '+' in str(ha): continue
        d.qpos[:]=q; mujoco.mj_forward(m,d); F=np.vstack([con('footL'),con('toeR')]); C.append((margin(F,d.subtree_com[1])+ (h-.35)*40 - 2*max(0,sh-.4) -.6*np.abs(q[I]-hk[I]).mean()*3,margin(F,d.subtree_com[1]),h,sh,q))
C.sort(key=lambda c:-c[0])
for i,c in enumerate(C[:12]): print(i,'reserve %.1f torso %.0f share %.2f'%(c[1],c[2]*100,c[3])); q=c[4]; H=move(hk[None].copy(),0,yaw(q),com(q))[0]; np.savez(f'c{i}_a.npz',Q=np.array([q,H]),abc=[0,1,0])
