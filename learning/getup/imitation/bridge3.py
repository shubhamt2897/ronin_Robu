"""Is there a pose with one hand still touching the floor while the weight is already over the feet? Then the hand can let go without a push."""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup')
import numpy as np
src=open('balance2.py').read(); a=src.split("Q=Q0.copy(); from scipy")[0].replace("src,out=sys.argv[1:3]","src='mix'"); exec(a); exec('\n'.join(l for l in src.split('\n') if l.startswith('XX')))
SRC=open('balance2.py').read(); a=SRC.split('Q=Q0.copy(); from scipy')[0].replace('src,out=sys.argv[1:3]',"src='mix'"); exec(a); hs=SRC[SRC.index('lim=m.actuator_forcerange'):SRC.index("print(' time")]; exec(hs)
SH=.4; from margin import margin; seed=int(sys.argv[1]); g=np.random.default_rng(seed); base=Q0[int(10.25*fps)].copy(); rq=R.from_quat(base[3:7],scalar_first=True); res=[]
b0=np.r_[-1,-1,.0,-2.2*np.ones(3),lo+1e-3]; b1=np.r_[1,1,.6,2.2*np.ones(3),hi-1e-3]
def f(x,HA,FE,full=False):
    put(x); P={c:con(c) for c in FE+HA}; e=[P[c][:,2]*40 for c in P]; S=np.vstack([P[c] for c in FE])[:,:2]; c=d.subtree_com[1][:2]; mid=S.mean(0); T=mid+(S-mid)*SH
    l,_=nnls(np.vstack([T.T,np.ones(len(T))*5]),np.r_[c,5]); miss_=T.T@l-c; e+=[miss_*40,np.minimum([pts(q)[:,2].min() for q in GE],0)*60]
    if full: return np.linalg.norm(miss_)*1000,max(np.abs(P[c][:,2]).max() for c in P)*1000
    return np.concatenate([np.ravel(v) for v in e]+[x[3:6]*.01,x[6:]*.01])
import time; t0=time.time(); sets=[(('handR',),('footL','footR')),(('handR',),('footL','toeR')),(('handL','handR'),('footL','footR'))]
while time.time()-t0<float(sys.argv[2]):
    HA,FE=sets[g.integers(len(sets))]; s=least_squares(f,g.uniform(b0,b1),bounds=(b0,b1),args=(HA,FE),max_nfev=50); w,h=f(s.x,HA,FE,True)
    if w<4 and h<4:
        q=d.qpos.copy(); sh,out_,st,who=hold(q); up=d.xmat[m.body('pelvis').id].reshape(3,3)[2,2]; res.append((sh,up,d.geom_xpos[gi('torso_col')][2],HA,FE,st,q))
        if sh<1.3 and out_<.3: print(f'margin {margin(np.vstack([con(k) for k in FE]),d.subtree_com[1]):.1f} cm share {sh:.2f} upright {up:.2f} torso {res[-1][2]*100:.0f} cm',HA,FE,st,flush=True)
print('found',len(res)); ok=[r for r in res if r[0]<1.3]
np.savez(f'safe_{seed}.npz',q=np.array([r[6] for r in ok]),share=[r[0] for r in ok],up=[r[1] for r in ok],h=[r[2] for r in ok],hand=['+'.join(r[3]) for r in ok],feet=['+'.join(r[4]) for r in ok])
