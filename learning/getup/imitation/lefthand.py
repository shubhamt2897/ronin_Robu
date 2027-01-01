"""Pose with BOTH hands on the floor and the weight already inside the feet, close to the one-hand pose. Then the left hand can be lifted without a push."""
import sys; sys.argv=['x']; exec(open('link4.py').read().split("E_=np.load('r25.npz')")[0].replace('_a=sys.argv; ',''))
from margin import margin
q0=np.load('c0_a.npz')['Q'][0]; W0=W.copy(); g=np.random.default_rng(3); bnds=(np.r_[-9*np.ones(6),lo],np.r_[9*np.ones(6),hi])
base=q0.copy(); rq=R.from_quat(q0[3:7],scalar_first=True); tgt=np.r_[q0[:3],0,0,0,q0[I]]; put(tgt); AF={c:con(c)[:,:2].copy() for c in('footL','toeR','handR')}; print('feet and hand heights',{c:con(c)[:,2].round(3).tolist() for c in AF})
def f(x,sh,full=False):
    put(x); P={c:con(c) for c in('footL','toeR','handR','handL')}; e=[P[c][:,2]*40 for c in P]+[(P[c][:,:2]-AF[c]).ravel()*20 for c in('footL','toeR')]
    F=np.vstack([P['footL'],P['toeR']])[:,:2]; c=d.subtree_com[1][:2]; mid=F.mean(0); T=mid+(F-mid)*sh; l,_=nnls(np.vstack([T.T,np.ones(len(T))*5]),np.r_[c,5]); e+=[(T.T@l-c)*60,np.minimum([pts(k)[:,2].min() for k in GE],0)*60]
    if full: return margin(F,c),max(np.abs(P[c_][:,2]).max() for c_ in P)*1000,np.linalg.norm(T.T@l-c)*1000
    return np.concatenate([np.ravel(v) for v in e]+[(x-tgt)*W0*.15])
best=[]
for k in range(140):
    sh=[.8,.6,.45][k%3]; x=tgt.copy(); x[3:6]+=g.normal(0,.35,3); x[6:]=(x[6:]+g.normal(0,.5,20)).clip(lo+1e-3,hi-1e-3); x[12:16]=g.uniform(lo[6:10],hi[6:10])
    s=least_squares(f,x,args=(sh,),bounds=bnds,max_nfev=70); mg,h,ms=f(s.x,sh,True)
    if h<4 and mg>.3:
        q=d.qpos.copy(); H=hold(q); dist=np.abs(s.x[6:]-tgt[6:]).max(); best.append((mg*1.0-1.2*dist-2*max(0,H[0]-.6),mg,h,H[0],H[1],dist,q))
best.sort(key=lambda b:-b[0]); print(len(best),'found'); [print('reserve %.1f cm, contact error %.1f mm, share %.2f, out %.1f, biggest joint change %.2f rad, torso %.0f cm'%(*b[1:6],(d.qpos.__setitem__(slice(None),b[6]),mujoco.mj_kinematics(m,d),d.geom_xpos[gi('torso_col')][2]*100)[2])) for b in best[:8]]
np.savez('both.npz',Q=np.array([b[6] for b in best[:8]]))
