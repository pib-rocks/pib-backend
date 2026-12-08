"""Train the two-hand transfer network (PyTorch, CPU, every core) and export it for numpy inference.

Data: tools/gen_transfer_cam.py episodes in which the left hand ended up holding the cube. Input = 8 frames x 27
(pibsim.transfer_cam: both arms' joints as read, both hand commands, camera estimate, age, valid, 8 finger servo
readings; with TR_NO_FINGERS=1 the finger readings are left out, for the ablation), target = the teacher's next 10
commands for both arms and hands (arm targets relative to the joints as read, hands absolute), standardised.
Network: DEPTH x [Linear WIDTH -> LayerNorm -> GELU] -> Linear 140. AdamW, Huber loss, cosine learning rate over a
fixed wall-clock budget; 5 % of the episodes held out for validation. Inputs and targets are gathered per batch from
the recorded ticks (no stacked copy of the data set in memory).

usage: train_transfer.py DATA_DIR OUT.npz MINUTES [WIDTH] [DEPTH] [KEY=VALUE ...]
       (KEY=VALUE arguments set options such as TR_NO_FINGERS=1; the job runner passes no environment)"""
import os
import sys

for _a in [a for a in sys.argv[1:] if "=" in a and a.split("=", 1)[0].isupper()]:
    os.environ[_a.split("=", 1)[0]] = _a.split("=", 1)[1]
    sys.argv.remove(_a)
import glob  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from pibsim.policy_big import BigPolicy  # noqa: E402
from pibsim.transfer_cam import ACT_TR as ACT, HIST_N, HIST_STRIDE, OBS_BASE, OBS_TR as OBS_CAM  # noqa: E402

NO_FINGERS = os.environ.get("TR_NO_FINGERS", "0") == "1"     # ablation: the same data without the finger readings
OBS_IN = OBS_BASE if NO_FINGERS else OBS_CAM

K = 10
REL = [(slice(0, 6), slice(0, 6)), (slice(7, 13), slice(7, 13))]   # (action part, observation part) made relative


class Split:
    """All ticks of a set of episodes, with the indices that gather each tick's input history and target chunk."""

    def __init__(self, eps):
        self.O = np.concatenate([o for o, _ in eps])
        self.A = np.concatenate([a for _, a in eps])
        hs, cs, off = [], [], 0
        for o, _ in eps:
            T = len(o)
            t = np.arange(T)
            hs.append(off + np.maximum(t[:, None] - HIST_STRIDE * np.arange(HIST_N)[None, :], 0))
            cs.append(off + np.minimum(t[:, None] + np.arange(K)[None, :], T - 1))
            off += T
        self.hidx = np.concatenate(hs).astype(np.int32)
        self.cidx = np.concatenate(cs).astype(np.int32)
        self.n = len(self.O)

    def X(self, idx):
        return self.O[self.hidx[idx]].reshape(len(idx), HIST_N * self.O.shape[1])

    def Y(self, idx):
        Y = self.A[self.cidx[idx]]
        for a_sl, o_sl in REL:
            Y[:, :, a_sl] -= self.O[idx][:, None, o_sl]
        return Y.reshape(len(idx), K * ACT)


def load(data):
    good, n_eps = set(), 0
    for fn in glob.glob(os.path.join(data, "meta_*.jsonl")):
        for line in open(fn):
            try:
                r = json.loads(line)
            except Exception:
                continue
            n_eps += 1
            if r["held_left"]:
                good.add(r["seed"])
    tr, va = [], []
    for seed in sorted(good):
        fn = os.path.join(data, f"tr_{seed}.npz")
        if not os.path.exists(fn):
            continue
        z = np.load(fn)
        obs, act = z["obs"].astype(np.float32), z["act"].astype(np.float32)
        if len(obs) < 20 or obs.shape[1] != OBS_CAM:
            continue
        (va if seed % 20 == 7 else tr).append((obs[:, :OBS_IN].copy(), act))
    if not va:
        va = [tr.pop()]
    return Split(tr), Split(va), dict(episodes_recorded=n_eps, episodes_used=len(good), used_files=len(tr) + len(va))


def main():
    data, out, minutes = sys.argv[1], sys.argv[2], float(sys.argv[3])
    width = int(sys.argv[4]) if len(sys.argv) > 4 else 1024
    depth = int(sys.argv[5]) if len(sys.argv) > 5 else 3
    import torch
    import torch.nn as nn
    torch.set_num_threads(os.cpu_count())
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    t_load = time.time()
    tr, va, dinfo = load(data)
    sub = rng.choice(tr.n, min(tr.n, 400_000), replace=False)       # normalisation statistics from a large sample
    Xs, Ys = tr.X(sub), tr.Y(sub)
    x_mu, x_sd = Xs.mean(0), Xs.std(0) + 1e-4
    y_mu, y_sd = Ys.mean(0), Ys.std(0) + 1e-4
    x_sd[x_sd < 1e-3] = 1.0                         # constant inputs (e.g. a flag that never changes) stay as they are
    del Xs, Ys
    print(f"data: {dinfo}, train {tr.n} / val {va.n} samples, input {HIST_N * OBS_IN}"
          f"{' (no finger readings)' if NO_FINGERS else ''}, output {K * ACT}, loaded in {time.time() - t_load:.0f}s; "
          f"{torch.get_num_threads()} threads", flush=True)

    def xin(X):
        return torch.from_numpy(np.clip((X - x_mu) / x_sd, -10, 10).astype(np.float32))

    def yout(Y):
        return torch.from_numpy(((Y - y_mu) / y_sd).astype(np.float32))
    vsel = rng.choice(va.n, min(va.n, 60000), replace=False)
    Xv, Yv = xin(va.X(vsel)), yout(va.Y(vsel))
    layers, d_in = [], HIST_N * OBS_IN
    for _ in range(depth):
        layers += [nn.Linear(d_in, width), nn.LayerNorm(width), nn.GELU(approximate="tanh")]
        d_in = width
    layers.append(nn.Linear(d_in, K * ACT))
    net = nn.Sequential(*layers)
    n_params = sum(p.numel() for p in net.parameters())
    opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-4)
    lossf = nn.SmoothL1Loss(beta=0.2)
    B, base_lr, warm = 2048, 1e-3, 300
    budget = 60 * minutes
    t0, step, curve, last_print = time.time(), 0, [], 0.0

    def val():
        net.eval()
        with torch.no_grad():
            pv = net(Xv)
            l = float(lossf(pv, Yv))
            idx = list(range(0, 6)) + list(range(7, 13))
            first = (pv[:, idx] - Yv[:, idx]) * torch.from_numpy(y_sd[idx])
            mae_deg = float(first.abs().mean()) * 180 / math.pi
        net.train()
        return l, mae_deg

    print(f"network {depth} x {width}, {n_params / 1e6:.2f} M parameters; budget {minutes:.0f} min", flush=True)
    while True:
        el = time.time() - t0
        if el > budget:
            break
        lr = base_lr * min(1.0, (step + 1) / warm) * 0.5 * (1 + math.cos(math.pi * min(1.0, el / budget)))
        for gq in opt.param_groups:
            gq["lr"] = lr
        idx = rng.integers(0, tr.n, B)
        loss = lossf(net(xin(tr.X(idx))), yout(tr.Y(idx)))
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
        step += 1
        if el - last_print > 60 or step == 50:
            vl, vdeg = val()
            curve.append(dict(t=round(el), step=step, train=round(float(loss.detach()), 5), val=round(vl, 5), val_first_mae_deg=round(vdeg, 3)))
            print(f"{el / 60:5.1f} min step {step} ({step * B / tr.n:.1f} epochs) lr {lr:.2e} train {float(loss.detach()):.4f} "
                  f"val {vl:.4f} first-action error {vdeg:.2f} deg", flush=True)
            last_print = el
    vl, vdeg = val()
    curve.append(dict(t=round(time.time() - t0), step=step, val=round(vl, 5), val_first_mae_deg=round(vdeg, 3)))
    lin = [m for m in net if isinstance(m, nn.Linear)]
    lns = [m for m in net if isinstance(m, nn.LayerNorm)]
    Ws = [m.weight.detach().numpy().T.copy() for m in lin]
    bs = [m.bias.detach().numpy().copy() for m in lin]
    gs = [m.weight.detach().numpy().copy() for m in lns]
    bes = [m.bias.detach().numpy().copy() for m in lns]
    frame = ("right q_read 6, right hand 1, left q_read 6, left hand 1, cube estimate 3, age 1, valid 1"
             + ("" if NO_FINGERS else ", finger servo readings 8 (index, middle, thumb opposition, thumb stretch; right then left)"))
    info = dict(data=dinfo, train_samples=int(tr.n), val_samples=int(va.n), params=int(n_params), width=width,
                depth=depth, steps=step, batch=B, epochs=round(step * B / tr.n, 2), minutes=minutes, curve=curve,
                fingers=not NO_FINGERS, input=f"8 frames x [{frame}], 0.1 s apart",
                output="10 x [right arm target - q_read (6), right hand (1), left arm target - q_read (6), left hand (1)]")
    BigPolicy.save(out, Ws, bs, gs, bes, x_mu, x_sd, y_mu, y_sd, K, ACT, HIST_N, HIST_STRIDE, info)
    pol = BigPolicy(out)
    with torch.no_grad():
        ref = net.eval()(Xv[:256]).numpy() * y_sd + y_mu
    got = pol.forward(va.X(vsel[:256]))
    print(f"saved {out}: {step} steps, {info['epochs']} epochs, val {vl:.4f}, first-action error {vdeg:.2f} deg; "
          f"numpy export check max diff {np.abs(ref - got).max():.2e}", flush=True)


if __name__ == "__main__":
    main()
