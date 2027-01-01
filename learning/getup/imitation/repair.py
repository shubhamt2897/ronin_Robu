"""Repairs the start of the example: no part below the floor, parts that touched stay on the floor, weight above them. repair.py IN.npz OUT.npz END"""
import sys; _in,_out,_end=sys.argv[1],sys.argv[2],float(sys.argv[3]); sys.argv=['x']; exec(open('balance4.py').read().split("def mixp")[0])
from scipy.spatial.transform import Slerp
S6=np.load(_in); Q=S6['Q'].copy(); f=float(S6['fps']); K=int(_end*f); nm=lambda g:m.geom(g).name.replace('_col','')
low=lambda: np.array([pts(g)[:,2].min() for g in GE])
def touching(q,h=.010): d.qpos[:]=q; mujoco.mj_kinematics(m,d); return low()<h
T=np.array([touching(q) for q in Q[:K+1]])
for g in range(T.shape[1]):                                       # a part touches or not for at least 0.4 s, no flicker
    k=10; T[:,g]=np.convolve(np.pad(T[:,g].astype(float),(k//2,k//2),mode='edge'),np.ones(k+1)/(k+1),'valid')>.5
def mis(x,t,tgt,prev,ww):
    put(x); z=[pts(g) for g in GE]; l=np.array([p[:,2].min() for p in z]); e=[ww*(x-tgt),(x-prev)*np.r_[8*np.ones(3),2.5*np.ones(3),1.2*np.ones(20)],np.minimum(l,0)*150,l[t]*40]
    P=[p[p[:,2]<p[:,2].min()+.01] for p,tt in zip(z,t) if tt]
    if P: S=np.vstack(P)[:,:2]; c=d.subtree_com[1][:2]; mid=S.mean(0); S=mid+(S-mid)*.8; w,_=nnls(np.vstack([S.T,np.ones(len(S))*5]),np.r_[c,5]); e.append((S.T@w-c)*30)
    else: e.append(np.zeros(2))
    return np.concatenate([np.ravel(v) for v in e])
def fix(q,t,p,w=1.):
    global base,rq
    base=q.copy(); rq=R.from_quat(q[3:7],scalar_first=True); tgt=np.r_[q[:3],0,0,0,q[I]]; pv=np.r_[p[:3],(R.from_quat(p[3:7],scalar_first=True)*rq.inv()).as_rotvec(),p[I]]
    ww=w*np.r_[1,1,2,1*np.ones(3),.4*np.ones(20)]
    s=least_squares(mis,np.r_[pv[:6],pv[6:].clip(lo+1e-4,hi-1e-4)],bounds=(np.r_[-9*np.ones(6),lo],np.r_[9*np.ones(6),hi]),args=(t,tgt,pv,ww),max_nfev=40); put(s.x); return d.qpos.copy()
A=Q.copy(); p=Q[K].copy()
for r_ in range(3):
    p=A[K].copy()
    for k in range(K-1,-1,-1): p=fix(A[k],T[k],p); A[k]=p
    if r_<2:                                                      # smooth over 0.4 s, then once more
        n=11; w=np.hanning(n+2)[1:-1]; w/=w.sum(); B=A.copy()
        for k in range(1,len(B)):
            if B[k,3:7]@B[k-1,3:7]<0: B[k,3:7]*=-1
        for j in range(B.shape[1]): c=np.convolve(np.pad(B[:K+30,j],n//2,mode='edge'),w,'valid'); B[:K,j]=c[:K]
        B[:,3:7]/=np.linalg.norm(B[:,3:7],axis=1)[:,None]; A=B
def report(X,name):
    deep=[];h=[]
    for q in X[:K+1:4]: d.qpos[:]=q; mujoco.mj_kinematics(m,d); deep.append(low().min()); h.append(hold(q))
    print(name,'deepest %.1f cm'%(100*min(deep)),'| share of servo torque: median %.2f, highest %.2f'%(np.median([x[0] for x in h]),max(x[0] for x in h)),'| not in balance %d of %d'%(sum(x[1]>.6 for x in h),len(h)),'| fastest joint %.2f rad/s'%(np.abs(np.diff(X[:K+2,7:],axis=0)).max()*f))
    return h
report(Q,'before:'); h=report(A,'after: '); 
for i,x in enumerate(h):
    if i%3==0: print('%.1f s share %.2f out %.1f torso %.0f cm, touches:'%(i*4/f,x[0],x[1],100*A[i*4][2]),' '.join(sorted(x[3])))
np.savez(_out,Q=A,fps=f)
