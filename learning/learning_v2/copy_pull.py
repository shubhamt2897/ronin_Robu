"""The policy learns to do by itself what "policy + pull towards the person" does. The teacher sees exactly what the pupil sees.

This is how version 7 started from version 6:
    python copy_pull.py . runs/kept/6b_from_version3/14.9.pt copied_person 0.3 6 2 0
(code folder, start, name in runs/, pull, minutes, processor cores, seed)"""
import sys,os,io,contextlib,copy,pathlib,time,csv
V,start,name,pull,minutes,thr,seed=sys.argv[1],os.path.abspath(sys.argv[2]),sys.argv[3],float(sys.argv[4]),float(sys.argv[5]),int(sys.argv[6]),int(sys.argv[7])
sys.argv=['x','--robot','humanoid']; sys.path.insert(0,V); os.chdir(V)
import torch, numpy as np
from dataclasses import asdict
import pretrain_cpu as P, stage2_uneven as S, human_like as H
from trainer import Runner, ppo
torch.set_num_threads(thr); out=pathlib.Path(V)/'runs'/name; out.mkdir(parents=True,exist_ok=True); Runner.folder=out
env=P.CpuEnv(S.STAGE,512,thr,seed)
with contextlib.redirect_stdout(io.StringIO()):
    r=Runner(env,asdict(ppo('x',1)),str(out),'cpu'); r.load(start)
actor=r.alg.actor; old=copy.deepcopy(actor).eval(); stand=env.legs.stand; SP,ACT=H._load('cpu'); J=H.JOINTS
for p in old.parameters(): p.requires_grad_(False)
def teacher(o):
    x=o['actor']; v=(x[:,6]/8); ang=x[:,9:21]/2+stand; c=v.clamp(SP[0],SP[-1])
    i=(torch.searchsorted(SP,c.contiguous(),right=True)-1).clamp(0,len(SP)-2); f=((c-SP[i])/(SP[i+1]-SP[i]))[:,None,None]
    want=ACT[i]*(1-f)+ACT[i+1]*f; k=((ang[:,None,J]-want)**2).mean(-1).argmin(1); y=old(o).clone()
    g=pull*(((v-.04)/.02).clamp(0,1)*((.155-v)/.03).clamp(0,1))[:,None]; y[:,J]+=g*(want[torch.arange(len(k)),k]-ang[:,J])/.25
    return y
params=[p for n,p in actor.named_parameters() if 'mlp' in n]; opt=torch.optim.Adam(params,lr=3e-4); X,Y,k,size=[],[],0,600; actor.eval(); obs=env.get_observations(); t0=last=time.time(); E=[]
while time.time()-t0<minutes*60:
    far=(time.time()-t0)/(minutes*60)
    for gr in opt.param_groups: gr['lr']=3e-4*(1-far)+1e-5
    with torch.no_grad(): y=teacher(obs); mine=actor(obs)
    x=obs['actor'].clone(); E.append([((mine-y)**2).mean().item(),((old(obs)-y)**2).mean().item()])
    if len(X)<size: X.append(x);Y.append(y)
    else: X[k%size],Y[k%size]=x,y
    k+=1; shake=0.1*torch.randn_like(mine)*(torch.arange(512)%4==0)[:,None]
    obs=env.step(mine+shake)[0]
    if len(X)>16:
        for _ in range(3):
            i=np.random.randint(0,len(X),4); a=torch.cat([X[j] for j in i]); b=torch.cat([Y[j] for j in i]); loss=((actor({'actor':a,'critic':a})-b)**2).mean()
            opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(params,1.0); opt.step()
    if time.time()-last>60:
        last=time.time(); e=np.mean(E[-100:],0); print(f'minute {(last-t0)/60:.0f}: error {e[0]:.4f}, without learning {e[1]:.4f}',flush=True)
actor.train(); r.save(str(out/'model.pt')); print('saved',out,flush=True)
