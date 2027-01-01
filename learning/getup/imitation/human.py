import numpy as np
from scipy.spatial.transform import Rotation as R
A=R.from_matrix([[1,0,0],[0,0,-1],[0,1,0]]); U=0.05644
def bvh(path):
    L=open(path).read().split('\n'); J=[]; st=[]; i=0
    while not L[i].strip().startswith('MOTION'):
        t=L[i].split()
        if t and t[0] in('ROOT','JOINT','End'): J.append(dict(n=t[1] if t[0]!='End' else J[-1]['n']+'_end',p=st[-1] if st else -1,c=[]))
        elif t and t[0]=='{': st.append(len(J)-1)
        elif t and t[0]=='}': st.pop()
        elif t and t[0]=='OFFSET': J[-1]['o']=np.array(t[1:],float)
        elif t and t[0]=='CHANNELS': J[-1]['c']=t[2:]
        i+=1
    return J,np.array([x.split() for x in L[i+3:] if x.strip()],float),float(L[i+2].split()[-1])
def fk(J,D):
    """positions (T,J,3) in metres, z up, and rotations per joint"""
    P=[];Q=[];k=0;T=len(D)
    for j in J:
        o=np.tile(j['o'],(T,1)); r=R.identity(T)
        for c in j['c']:
            v=D[:,k];k+=1
            if 'position' in c:
                if j['p']<0:o[:,'XYZ'.index(c[0])]=v
            else: r=r*R.from_euler(c[0],v[:,None],degrees=True)
        if j['p']<0:P.append(o);Q.append(r)
        else:P.append(P[j['p']]+Q[j['p']].apply(o));Q.append(Q[j['p']]*r)
    return np.stack([A.apply(p)*U for p in P],1),[A*q*A.inv() for q in Q]
