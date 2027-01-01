"""Second step: good poses from repair.py joined smoothly. Repairs the start of the example: no part below the floor, parts that touched stay on the floor, weight above them. repair.py IN.npz OUT.npz END"""
import sys; _in,_out,_end=sys.argv[1],sys.argv[2],float(sys.argv[3]); sys.argv=['x']; exec(open('balance4.py').read().split("def mixp")[0])
from scipy.spatial.transform import Slerp
S6=np.load(_in); Q=S6['Q'].copy(); f=float(S6['fps']); K=int(_end*f); nm=lambda g:m.geom(g).name.replace('_col','')
low=lambda: np.array([pts(g)[:,2].min() for g in GE])
def touching(q,h=.010): d.qpos[:]=q; mujoco.mj_kinematics(m,d); return low()<h
T=np.array([touching(q) for q in Q[:K+1]])
for g in range(T.shape[1]):                                       # a part touches or not for at least 0.4 s, no flicker
    k=10; T[:,g]=np.convolve(np.pad(T[:,g].astype(float),(k//2,k//2),mode='edge'),np.ones(k+1)/(k+1),'valid')>.5
PW=.25
def mis(x,t,tgt,prev,ww):
    put(x); z=[pts(g) for g in GE]; l=np.array([p[:,2].min() for p in z]); e=[ww*(x-tgt),PW*(x-prev)*np.r_[8*np.ones(3),2.5*np.ones(3),1.2*np.ones(20)],np.minimum(l,0)*150,l[t]*40]
    P=[p[p[:,2]<p[:,2].min()+.01] for p,tt in zip(z,t) if tt]
    if P: S=np.vstack(P)[:,:2]; c=d.subtree_com[1][:2]; mid=S.mean(0); S=mid+(S-mid)*.8; w,_=nnls(np.vstack([S.T,np.ones(len(S))*5]),np.r_[c,5]); e.append((S.T@w-c)*30)
    else: e.append(np.zeros(2))
    return np.concatenate([np.ravel(v) for v in e])
def fix(q,t,p,w=1.):
    global base,rq
    base=q.copy(); rq=R.from_quat(q[3:7],scalar_first=True); tgt=np.r_[q[:3],0,0,0,q[I]]; pv=np.r_[p[:3],(R.from_quat(p[3:7],scalar_first=True)*rq.inv()).as_rotvec(),p[I]]
    ww=w*np.r_[1,1,2,1*np.ones(3),.4*np.ones(20)]
    s=least_squares(mis,np.r_[pv[:6],pv[6:].clip(lo+1e-4,hi-1e-4)],bounds=(np.r_[-9*np.ones(6),lo],np.r_[9*np.ones(6),hi]),args=(t,tgt,pv,ww),max_nfev=40); put(s.x); return d.qpos.copy()

G7=np.load('safe7.npz')['Q']; back=Q[0].copy(); t0=touching(back); back=fix(back,T[0],back)
KEY=[back,G7[int(2.5*f)],G7[int(3.3*f)],G7[int(4.6*f)],G7[int(5.6*f)],Q[int(6.4*f)]]
def show(q): h=hold(q); return 'share %.2f, out %.1f, %s'%(h[0],h[1],' '.join(sorted(h[3])))
for i,q in enumerate(KEY): print('key',i,'height %.0f'%(100*q[2]),show(q))
def lerp(a,b,s): q=a+(b-a)*s; b_=b[3:7] if a[3:7]@b[3:7]>0 else -b[3:7]; q[3:7]=Slerp([0,1],R.from_quat([a[3:7],b_],scalar_first=True))(s).as_quat(scalar_first=True); return q
OUT=[KEY[0]]
for a,b in zip(KEY[:-1],KEY[1:]):
    c=touching(a)&touching(b); n=30; p=a.copy(); seg=[]
    print('  joined with contact:',[nm(g) for g,t in zip(GE,c) if t],'| joint distance deg',np.degrees(np.abs(b[7:]-a[7:]).max()).round())
    for u in np.linspace(0,1,n+1)[1:]:
        p=fix(lerp(a,b,u),c if u<1 else touching(b),p,3.); seg.append(p)
    J=np.abs(np.diff(np.array([OUT[-1]]+seg)[:,7:],axis=0)).max(); H=[hold(q) for q in seg[::3]]
    print('  biggest step %.2f rad, highest share %.2f, not in balance %d of %d'%(J,max(h[0] for h in H),sum(h[1]>.6 for h in H),len(H)),flush=True); OUT+=seg
X=np.vstack([OUT,Q[int(6.4*f)+1:]]); N=len(OUT)
for k in range(1,len(X)):
    if X[k,3:7]@X[k-1,3:7]<0: X[k,3:7]*=-1
v=np.abs(np.diff(X[:N,7:],axis=0)).max(1); w=2*np.arccos(np.clip(np.abs((X[1:N,3:7]*X[:N-1,3:7]).sum(1)),0,1)); dt=np.maximum(np.maximum(v/.8,w/.8),.02); dt=np.convolve(np.pad(dt,2,mode='edge'),np.ones(5)/5,'valid'); dt=np.maximum(dt,v/.9)
t=np.r_[0,np.cumsum(dt)]; tn=np.arange(0,t[-1],1/f); S=np.stack([np.interp(tn,t,X[:N,j]) for j in range(X.shape[1])],1); S[:,3:7]/=np.linalg.norm(S[:,3:7],axis=1)[:,None]
Y=np.vstack([S,Q[int(6.4*f):]]); deep=[]
for q in Y: d.qpos[:]=q; mujoco.mj_kinematics(m,d); deep.append(100*low().min())
print('new example %.1f s, start part %.1f s (key poses at'%(len(Y)/f,t[-1]),t[::30].round(1),'), deepest %.1f cm, fastest joint %.2f rad/s'%(min(deep),np.abs(np.diff(Y[:,7:],axis=0)).max()*f))
np.savez(_out,Q=Y,fps=f,start=t[-1],keys=t[::30])
