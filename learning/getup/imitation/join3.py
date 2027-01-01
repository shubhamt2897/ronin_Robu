"""The complete example: kneeling part (bal) + both hands and feet + hand on the floor + standing (r25), jumps eased, 1.4 times slower than the person."""
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
f=25.
def br(a,b,T):
    n=int(T*f); s=np.linspace(0,1,n+2)[1:-1]; s=s*s*(3-2*s); o=a+(b-a)*s[:,None]; o[:,3:7]=Slerp([0,1],R.from_quat([a[3:7],b[3:7]],scalar_first=True))(s).as_quat(scalar_first=True); return o
def ease(Q,i,j,T): return np.vstack([Q[:i+1],br(Q[i],Q[j],T),Q[j:]])
Q=np.load('back.npz')['Q']
for lim in range(12):                                     # every jump becomes a short, smooth passage
    J=np.abs(np.diff(Q[:,7:],axis=0)).max(1); k=int(J.argmax())
    if J[k]<.13: break
    i=k; j=k+1
    while i>0 and J[i-1]>.06: i-=1
    while j<len(Q)-1 and J[j]>.06: j+=1
    d=np.abs(Q[j,7:]-Q[i,7:]).max(); Q=ease(Q,i,j,max(.25,d/1.8))
for k in range(1,len(Q)):
    if Q[k,3:7]@Q[k-1,3:7]<0: Q[k,3:7]*=-1
t=np.arange(len(Q))/f*1.25; tn=np.arange(0,t[-1],1/f); Q=np.stack([np.interp(tn,t,Q[:,c]) for c in range(Q.shape[1])],1); Q[:,3:7]/=np.linalg.norm(Q[:,3:7],axis=1)[:,None]
np.savez('/home/claude/ronin/learning/getup/imitation/from_back.npz',Q=Q,fps=f); np.savez('fullb.npz',Q=Q,fps=f); print('%.1f s, biggest step %.2f rad'%(len(Q)/f,np.abs(np.diff(Q[:,7:],axis=0)).max()))
