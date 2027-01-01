"""chain.py MODEL.pt RUN.npz ... OUT-PREFIX   goes on with the trained model from the last state of a planner run"""
import sys; sys.path.insert(0,'/home/claude/ronin/learning/getup/imitation/training')
import numpy as np,torch,task,mujoco,imitate as train
torch.set_num_threads(1); s=torch.load(sys.argv[1],weights_only=False); e=task.GetUp(32,1,1.0,7); pi=train.Net(e.obs()[0].shape[1],20); pi.load_state_dict(s['pi']); T0=6.4; res=[]
for r in sys.argv[2:-1]:
    z=np.load(r)
    if not z['ok']: print(r.split('/')[-1],'did not reach the start pose'); res.append((0,32)); continue
    e.eval_start=T0; e.reset(np.arange(32)); q,v=z['frames'][-1],z['qvel'][-1]; e.qpos[:]=q; e.qvel[:]=v; d=e.datas[0]
    d.qpos[:]=q; d.qvel[:]=v; d.ctrl[:]=e.stand; mujoco.mj_forward(e.m,d); e.sens[:]=d.sensordata; e.age[:]=-1.0          # a second to settle in
    alive=np.ones(32,bool); won=np.zeros(32,bool); F=[]; end=np.full(32,np.nan)
    for t in range(int((e.T-T0+task.HOLD)/task.DT)+2):
        with torch.no_grad(): a=pi(torch.from_numpy(e.obs()[0])).numpy()
        F.append(e.qpos.copy()); ph=e.ph.copy(); _,i=e.step(a.astype(float)); won|=alive&i['won']; n=alive&i['done']; end[n]=ph[n]; alive&=~i['done']
        if not alive.any(): break
    print(r.split('/')[-1],'then the trained model: stands',won.sum(),'of 32','' if won.all() else '| lost at %.1f s'%np.median(end[~won]),flush=True); res.append((won.sum(),32))
    k=int(np.nonzero(won)[0][0]) if won.any() else int(np.nanargmax(end)); n=int((end[k]-T0)/task.DT); f=np.array(F)[:n,k]; N=len(z['qpos']); A=z['frames']; t=(np.arange(N)[:,None]*.05+np.array([0,.02,.04])).ravel()[:len(A)]; tn=np.arange(0,t[-1],.02); A=A.copy()
    for j in range(1,len(A)):
        if A[j,3:7]@A[j-1,3:7]<0: A[j,3:7]*=-1
    P=np.stack([np.interp(tn,t,A[:,j]) for j in range(A.shape[1])],1); np.savez(sys.argv[-1]+r.split('/')[-1],frames=np.vstack([P,f]),share=won.mean(),won=won.any(),change=len(P))
