"""Run the learned pouring policy: same MLP chunk policy and temporal ensembling as the cup skill,
with the pouring observation (arm joints, hand, jug position, jug upright-ness, glass position)."""
import numpy as np

from .policy import K
from .pour import observe_pour


def run_pour_policy(sim, policy, duration=15.0, ensemble_k=0.05, label="learned policy"):
    n = int(round(duration / sim.dt_ctrl))
    preds = []
    sim.events.append((sim.t, label))
    for t in range(n):
        obs = observe_pour(sim)
        chunk = policy.predict(obs)
        chunk[:, :6] += obs[:6]
        preds.append((t, chunk))
        preds = [(t0, c) for (t0, c) in preds if t - t0 < K]
        acts = np.array([c[t - t0] for t0, c in preds])
        ws = np.exp(-ensemble_k * np.array([t - t0 for t0, _ in preds]))
        a = np.average(acts, axis=0, weights=ws)
        sim._tick(np.clip(a[:6], sim.ik.lo, sim.ik.hi), float(np.clip(a[6], 0.0, 1.0)))
