"""Example made of movements that worked in physics at the real torque: b_x1_s2 (back to one hand) and r25_hand (one hand to standing). With the servo commands."""
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from scipy.signal import savgol_filter as sg
f=50.; O='/home/claude/ronin/learning/getup/imitation/'
yaw=lambda q:(lambda v:np.arctan2(v[1],v[0]))(R.from_quat(q[3:7],scalar_first=True).apply([0,-1,0]))
def load(n):
    z=np.load(f'run/{n}.npz'); F=z['frames']; N=len(z['qpos']); t=(np.arange(N)[:,None]*.05+np.array([0,.02,.04])+.004).ravel()[:len(F)]; tn=np.arange(.01,N*.05-.02,1/f)
    for k in range(1,len(F)):
        if F[k,3:7]@F[k-1,3:7]<0: F[k,3:7]*=-1
    Q=np.stack([np.interp(tn,t,F[:,j]) for j in range(F.shape[1])],1); C=np.stack([np.interp(tn,np.arange(N)*.05,z['plan'][:,0,j]) for j in range(20)],1); return Q,C
(A,Ca),(B,Cb)=load('b_x1_s2'),load('r25_hand')
# best place to change over: most alike joints, height and lean
g=lambda Q:np.array([R.from_quat(q[3:7],scalar_first=True).as_matrix()[2] for q in Q]); ia=np.arange(int(18*f),int(20.6*f),3); ib=np.arange(0,int(2.5*f),3); ga,gb=g(A[ia]),g(B[ib]); best=min(((np.abs(A[i,7:]-B[j,7:]).mean()+2*np.linalg.norm(ga[a]-gb[b])+4*abs(A[i,2]-B[j,2]),i,j) for a,i in enumerate(ia) for b,j in enumerate(ib)))
_,i,j=best; print('change over: run 1 at %.2f s, run 2 at %.2f s, unlikeness %.2f, biggest joint difference %.2f rad'%(i/f,j/f,best[0],np.abs(A[i,7:]-B[j,7:]).max()))
r=R.from_euler('z',yaw(A[i])-yaw(B[j])); o=B[j,:2].copy(); B[:,:2]=r.apply(np.c_[B[:,:2]-o,np.zeros(len(B))])[:,:2]+A[i,:2]; B[:,3:7]=(r*R.from_quat(B[:,3:7],scalar_first=True)).as_quat(scalar_first=True)
n=int(max(.5,np.abs(A[i,7:]-B[j,7:]).max()/1.5)*f); s=np.linspace(0,1,n+2)[1:-1]; s=s*s*(3-2*s); M=A[i]+(B[j]-A[i])*s[:,None]; M[:,3:7]=Slerp([0,1],R.from_quat([A[i,3:7],B[j,3:7]],scalar_first=True))(s).as_quat(scalar_first=True); Cm=Ca[i]+(Cb[j]-Ca[i])*s[:,None]
Q=np.vstack([A[:i+1],M,B[j:]]); C=np.vstack([Ca[:i+1],Cm,Cb[j:]])
for k in range(1,len(Q)):
    if Q[k,3:7]@Q[k-1,3:7]<0: Q[k,3:7]*=-1
Q=sg(Q,13,2,axis=0); C=sg(C,13,2,axis=0); Q[:,3:7]/=np.linalg.norm(Q[:,3:7],axis=1)[:,None]
np.savez(O+'physics.npz',Q=Q,C=C,fps=f); np.savez('physics.npz',Q=Q,fps=f); print('%.1f s, change over from %.1f to %.1f s'%(len(Q)/f,i/f,(i+n)/f))
