import sys; sys.argv=['x']+sys.argv[1:]
src=open('balance3.py').read().split("if __name__")[0]; exec(src)
for i in sys.argv[1:]:
    z=np.load(f'ref_{i}.npz'); Q=z['Q']; a,b,c=z['abc']; J=np.abs(np.diff(Q[:,7:],axis=0)).max(1); print('ref',i,'kneeling %.1f s, bridge pose %.1f s, up %.1f s, end %.1f'%(a/25,b/25,c/25,len(Q)/25),'| jumps:',[(round(k/25,2),round(J[k],2)) for k in np.nonzero(J>.2)[0]])
    for k in range(a-10,c+8,4):
        h=hold(Q[k]); print('%5.2f torso %.0f up %.2f share %.2f out %.1f %s %s'%(k/25,100*d.geom_xpos[gi('torso_col')][2],d.xmat[m.body('pelvis').id].reshape(3,3)[2,2],*h[:3],' '.join(sorted(h[3]))))
