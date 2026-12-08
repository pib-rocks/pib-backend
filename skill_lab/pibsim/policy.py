"""Neural pick-and-place policy: an MLP that maps the state (arm joints, hand command, cup position)
to the next K=10 actions (joint targets + hand command, 0.2 s), executed with temporal ensembling
(as in ACT, Zhao et al. 2023). Pure numpy at run time, so it runs anywhere (Windows, browser port)."""
import json

import numpy as np

K = 10           # action chunk length (ticks of 20 ms)
OBS_DIM = 11     # q(6) hand(1) cup_xyz(3) cup_up_z(1)
ACT_DIM = 7      # q_target(6) hand(1)


class MLPPolicy:
    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.W = [z[f"W{i}"] for i in range(int(z["n_layers"]))]
        self.b = [z[f"b{i}"] for i in range(int(z["n_layers"]))]
        self.x_mu, self.x_sd = z["x_mu"], z["x_sd"]
        self.y_mu, self.y_sd = z["y_mu"], z["y_sd"]

    def predict(self, obs):
        h = (np.asarray(obs, np.float64) - self.x_mu) / self.x_sd
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            h = h @ W + b
            if i < len(self.W) - 1:
                h = np.maximum(h, 0.0)
        return (h * self.y_sd + self.y_mu).reshape(K, ACT_DIM)

    @staticmethod
    def save(path, Ws, bs, x_mu, x_sd, y_mu, y_sd, info=None):
        arrs = {f"W{i}": W for i, W in enumerate(Ws)}
        arrs.update({f"b{i}": b for i, b in enumerate(bs)})
        np.savez(path, n_layers=len(Ws), x_mu=x_mu, x_sd=x_sd, y_mu=y_mu, y_sd=y_sd, **arrs)
        if info is not None:
            json.dump(info, open(str(path).replace(".npz", ".json"), "w"), indent=1)


def obs_vector(sim):
    qa, hand, cup, up = sim.observe()
    return np.concatenate([qa, hand, cup, up[2:3]])


def run_policy(sim, policy, duration=10.0, ensemble_k=0.1, label="learned policy", open_loop=0):
    """Closed-loop execution with temporal ensembling over overlapping chunks.
    open_loop=N > 0 instead executes the first N actions of each chunk before re-planning."""
    n = int(round(duration / sim.dt_ctrl))
    if open_loop > 0:
        sim.events.append((sim.t, label))
        t = 0
        while t < n:
            obs = obs_vector(sim)
            chunk = policy.predict(obs)
            chunk[:, :6] += obs[:6]
            for a in chunk[:open_loop]:
                if t >= n:
                    break
                sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))
                t += 1
        return
    preds = []   # (tick_made, chunk_absolute[K, 7])
    sim.events.append((sim.t, label))
    for t in range(n):
        obs = obs_vector(sim)
        chunk = policy.predict(obs)
        chunk[:, :6] += obs[:6]          # deltas -> absolute joint targets
        preds.append((t, chunk))
        preds = [(t0, c) for (t0, c) in preds if t - t0 < K]
        acts, ws = [], []
        for t0, c in preds:
            age = t - t0
            acts.append(c[age])
            ws.append(np.exp(-ensemble_k * age))
        a = np.average(np.array(acts), axis=0, weights=np.array(ws))
        q = np.clip(a[:6], sim.ik.lo, sim.ik.hi)
        sim._tick(q, float(np.clip(a[6], 0.0, 1.0)))
