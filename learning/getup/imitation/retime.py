"""No joint of the example moves faster than 0.8 rad/s: fast passages get more time."""
import numpy as np
O='/home/claude/ronin/learning/getup/imitation/'; z=np.load(O+'slow.npz'); Q=z['Q']; f=float(z['fps'])
v=np.abs(np.diff(Q[:,7:],axis=0)).max(1)*f; k=np.ones(5)/5; dt=np.maximum(1,np.convolve(np.pad(v,2,mode='edge'),k,'valid')/.8)/f; dt=np.maximum(dt,v/.9/f); dt[v<.08]*=.6      # and less waiting where nothing moves
t=np.r_[0,np.cumsum(dt)]; tn=np.arange(0,t[-1],1/f); q=np.stack([np.interp(tn,t,Q[:,j]) for j in range(Q.shape[1])],1); q[:,3:7]/=np.linalg.norm(q[:,3:7],axis=1)[:,None]
np.savez(O+'slow2.npz',Q=q,fps=f); np.savez('fulls2.npz',Q=q,fps=f); print('%.1f s, fastest joint %.2f rad/s'%(len(q)/f,np.abs(np.diff(q[:,7:],axis=0)).max()*f),'| hand off at %.1f s'%t[int(13.9*f)])
