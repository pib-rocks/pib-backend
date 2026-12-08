"""The camera-based sorting student, run in numpy (trained in PyTorch by tools/train_big.py).

Input: 8 frames of [joints as read (6), hand command (1), camera cube-centre estimate (3), estimate age (1),
valid flag (1), target pad (2)], 0.1 s apart. Output: the next K=10 commands (arm targets relative to the joints as
read, hand command). Linear -> LayerNorm -> GELU blocks."""
import json
import math

import numpy as np


class BigPolicy:
    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.n = int(z["n_hidden"])
        self.W = [z[f"W{i}"].astype(np.float32) for i in range(self.n + 1)]
        self.b = [z[f"b{i}"].astype(np.float32) for i in range(self.n + 1)]
        self.g = [z[f"g{i}"].astype(np.float32) for i in range(self.n)]
        self.be = [z[f"be{i}"].astype(np.float32) for i in range(self.n)]
        self.x_mu, self.x_sd = z["x_mu"].astype(np.float32), z["x_sd"].astype(np.float32)
        self.y_mu, self.y_sd = z["y_mu"].astype(np.float32), z["y_sd"].astype(np.float32)
        self.K, self.act_dim = int(z["K"]), int(z["act_dim"])
        self.hist_n, self.hist_stride = int(z["hist_n"]), int(z["hist_stride"])
        # trained on the first obs_keep inputs of each observation frame only (train_skill.py DROP_EFFORT=1)
        self.obs_keep = int(z["obs_keep"]) if "obs_keep" in z.files else None

    def forward(self, x):
        h = np.clip((np.asarray(x, np.float32) - self.x_mu) / self.x_sd, -10.0, 10.0)
        c = math.sqrt(2.0 / math.pi)
        for i in range(self.n):
            h = h @ self.W[i] + self.b[i]
            mu = h.mean(-1, keepdims=True)
            var = ((h - mu) ** 2).mean(-1, keepdims=True)
            h = (h - mu) / np.sqrt(var + 1e-5) * self.g[i] + self.be[i]
            h = 0.5 * h * (1.0 + np.tanh(c * (h + 0.044715 * h ** 3)))
        h = h @ self.W[self.n] + self.b[self.n]
        return h * self.y_sd + self.y_mu

    def predict(self, x):
        return self.forward(x).astype(np.float64).reshape(self.K, self.act_dim)

    @staticmethod
    def save(path, Ws, bs, gs, bes, x_mu, x_sd, y_mu, y_sd, K, act_dim, hist_n, hist_stride, info=None, extra=None):
        arrs = {f"W{i}": W for i, W in enumerate(Ws)}
        arrs.update({f"b{i}": b for i, b in enumerate(bs)})
        arrs.update({f"g{i}": g for i, g in enumerate(gs)})
        arrs.update({f"be{i}": b for i, b in enumerate(bes)})
        np.savez(path, n_hidden=len(gs), x_mu=x_mu, x_sd=x_sd, y_mu=y_mu, y_sd=y_sd, K=K, act_dim=act_dim,
                 hist_n=hist_n, hist_stride=hist_stride, **arrs, **(extra or {}))
        if info is not None:
            json.dump(info, open(str(path).replace(".npz", ".json"), "w"), indent=1)
