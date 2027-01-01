import glob,numpy as np
from human import *
for s in (140,111,114,139):
    for f in sorted(glob.glob(f'/home/claude/mocap/cmu-mocap/data/{s}/*.bvh')):
        J,D,dt=bvh(f); D=D[1:]; st=max(1,round(1/30/dt)); P,_=fk(J,D[::st]); n=[j['n'] for j in J]
        z=lambda k:P[:,n.index(k),2]
        fl=np.percentile(np.minimum(z('LeftFoot'),z('RightFoot')),5)
        h=z('Hips')-fl; hd=z('Head')-fl
        if hd.min()<.45 and hd.max()>1.2:
            i=np.linspace(0,len(h)-1,16).astype(int)
            print(f[-10:-4],'%.1fs'%(len(D)*dt),'head cm',(hd[i]*100).round().astype(int).tolist())
