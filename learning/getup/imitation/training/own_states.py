"""python own_states.py MODEL.pt   Lets the network move from the forearms on and keeps the states it gets into: the next training starts from them."""
import sys, numpy as np, torch, task, imitate as train
torch.set_num_threads(1); s = torch.load(sys.argv[1], weights_only=False); Q, V, P = [], [], []
for start in (4.8, 5.3, 5.8, 6.3, 6.8):
    e = task.GetUp(48, 2, 1.0, int(start * 10)); e.eval_start = start; e.reset(np.arange(48)); pi = train.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); alive = np.ones(48, bool)
    for t in range(int((17 - start) / task.DT)):
        with torch.no_grad(): a = pi(torch.from_numpy(e.obs()[0])).numpy()
        a = a + .05 * e.rng.normal(size=a.shape); _, i = e.step(a.astype(float)); alive &= ~i["done"]
        if e.eval_start + t * task.DT > 7.5 and t % 50 == 0:
            for k in np.nonzero(alive)[0]: Q.append(e.qpos[k].copy()); V.append(e.qvel[k].copy()); P.append(e.ph[k])
np.savez(task.HERE / "arrivals_own.npz", q=np.array(Q), v=np.array(V), ph=np.array(P)); print(len(Q), "own states, moments", np.histogram(P, bins=[7, 9, 11, 13, 15, 17])[0])
