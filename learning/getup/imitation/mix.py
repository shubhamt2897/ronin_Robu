"""Person's movement up to the lunge, then over the half kneel that Ronin can already stand up from."""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np, env as G
from scipy.spatial.transform import Rotation as R, Slerp
z=dict(np.load('114_02.npz')); Q=z['Q']; k=int(8.7*25); hk=np.load(G.HERE/'halfkneel.npz')['qpos']; st=np.load(G.HERE/'stand_ok.npz')['qpos']
yaw=lambda q:(lambda f:np.arctan2(f[1],f[0]))(R.from_quat(q[3:7],scalar_first=True).apply([0,-1,0]))
def turn(q):
    q=q.copy(); q[3:7]=(R.from_euler('z',yaw(Q[k])-yaw(q))*R.from_quat(q[3:7],scalar_first=True)).as_quat(scalar_first=True); q[:2]=Q[k,:2]; return q
def blend(a,b,T):
    n=int(T*25); s=np.linspace(0,1,n+1)[1:]; s=s*s*(3-2*s); o=a+(b-a)*s[:,None]; o[:,3:7]=Slerp([0,1],R.from_quat([a[3:7],b[3:7]],scalar_first=True))(s).as_quat(scalar_first=True); return o
A,B=turn(hk),turn(st); np.savez('mix.npz',Q=np.vstack([Q[:k+1],blend(Q[k],A,1.4),np.repeat(A[None],5,0),blend(A,B,1.8),np.repeat(B[None],12,0)]),fps=25)
