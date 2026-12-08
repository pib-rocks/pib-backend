"""Train the camera-based sorting student (PyTorch, CPU, every core) and export it for numpy inference.

Data: tools/gen_sort_cam.py calls whose cube ended on its pad. Input = 8 frames x 14 (pibsim.sort_cam.stack_history),
target = the teacher's next 10 commands (arm relative to the joints as read, hand absolute), both standardised.
Network: 3 x [Linear 1024 -> LayerNorm -> GELU] -> Linear 70 (~2.3 M parameters). AdamW, Huber loss, cosine learning
rate over a fixed wall-clock budget; 5 % of the layouts held out for validation.

usage: train_big.py DATA_DIR OUT.npz MINUTES [WIDTH] [DEPTH]"""
import glob
import json
import math
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from pibsim.policy_big import BigPolicy  # noqa: E402
from pibsim.sort_cam import HIST_N, HIST_STRIDE, OBS_CAM  # noqa: E402

K, ACT = 10, 7


def load(data):
    good, n_calls = set(), 0
    for fn in glob.glob(os.path.join(data, "meta_*.jsonl")):
        for line in open(fn):
            try:
                r = json.loads(line)
            except Exception:
                continue
            for s in r["subs"]:
                n_calls += 1
                if s.get("on_pad", s["success"]) and not s["dropped"]:
                    good.add((r["seed"], s["sub"]))
    Xtr, Ytr, Xva, Yva, seeds = [], [], [], [], set()
    for seed, sub in sorted(good):
        fn = os.path.join(data, f"cam_{seed}_{sub}.npz")
        if not os.path.exists(fn):
            continue
        z = np.load(fn)
        obs, act = z["obs"].astype(np.float32), z["act"].astype(np.float32)
        T = len(obs)
        if T < 20 or obs.shape[1] != OBS_CAM:
            continue
        t = np.arange(T)
        hidx = np.maximum(t[:, None] - HIST_STRIDE * np.arange(HIST_N)[None, :], 0)       # (T, 8)
        X = obs[hidx].reshape(T, HIST_N * OBS_CAM)
        cidx = np.minimum(t[:, None] + np.arange(K)[None, :], T - 1)                     # (T, K)
        Y = act[cidx].copy()
        Y[:, :, :6] -= obs[:, None, :6]
        Y = Y.reshape(T, K * ACT)
        seeds.add(seed)
        if seed % 20 == 7:
            Xva.append(X), Yva.append(Y)
        else:
            Xtr.append(X), Ytr.append(Y)
    if not Xva:                                   # tiny data sets: hold out the last call instead
        Xva, Yva = [Xtr.pop()], [Ytr.pop()]
    return (np.concatenate(Xtr), np.concatenate(Ytr), np.concatenate(Xva), np.concatenate(Yva),
            dict(calls_recorded=n_calls, calls_used=len(good), layouts=len(seeds)))


def main():
    data, out, minutes = sys.argv[1], sys.argv[2], float(sys.argv[3])
    width = int(sys.argv[4]) if len(sys.argv) > 4 else 1024
    depth = int(sys.argv[5]) if len(sys.argv) > 5 else 3
    import torch
    import torch.nn as nn
    torch.set_num_threads(os.cpu_count())
    torch.manual_seed(0)
    t_load = time.time()
    Xtr, Ytr, Xva, Yva, dinfo = load(data)
    x_mu, x_sd = Xtr.mean(0), Xtr.std(0) + 1e-4
    y_mu, y_sd = Ytr.mean(0), Ytr.std(0) + 1e-4
    x_sd[x_sd < 1e-3] = 1.0                         # constant inputs (e.g. a flag that never changes) stay as they are
    print(f"data: {dinfo}, train {len(Xtr)} / val {len(Xva)} samples, input {Xtr.shape[1]}, output {Ytr.shape[1]}, "
          f"loaded in {time.time() - t_load:.0f}s; {torch.get_num_threads()} threads", flush=True)
    Xt = torch.from_numpy((Xtr - x_mu) / x_sd)
    Yt = torch.from_numpy((Ytr - y_mu) / y_sd)
    Xv = torch.from_numpy((Xva - x_mu) / x_sd)
    Yv = torch.from_numpy((Yva - y_mu) / y_sd)
    layers, d_in = [], Xt.shape[1]
    for _ in range(depth):
        layers += [nn.Linear(d_in, width), nn.LayerNorm(width), nn.GELU(approximate="tanh")]
        d_in = width
    layers.append(nn.Linear(d_in, Yt.shape[1]))
    net = nn.Sequential(*layers)
    n_params = sum(p.numel() for p in net.parameters())
    opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-4)
    lossf = nn.SmoothL1Loss(beta=0.2)
    B, base_lr, warm = 2048, 1e-3, 300
    budget = 60 * minutes
    t0, step, curve, last_print = time.time(), 0, [], 0.0
    vsel = torch.randperm(len(Xv))[:60000]

    def val():
        net.eval()
        with torch.no_grad():
            pv = net(Xv[vsel])
            l = float(lossf(pv, Yv[vsel]))
            first = (pv[:, :6] - Yv[vsel][:, :6]) * torch.from_numpy(y_sd[:6])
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
        idx = torch.randint(0, len(Xt), (B,))
        loss = lossf(net(Xt[idx]), Yt[idx])
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
        step += 1
        if el - last_print > 60 or step == 50:
            vl, vdeg = val()
            curve.append(dict(t=round(el), step=step, train=round(float(loss), 5), val=round(vl, 5), val_first_mae_deg=round(vdeg, 3)))
            print(f"{el / 60:5.1f} min step {step} ({step * B / len(Xt):.1f} epochs) lr {lr:.2e} train {float(loss):.4f} "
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
    info = dict(data=dinfo, train_samples=int(len(Xt)), val_samples=int(len(Xv)), params=int(n_params), width=width,
                depth=depth, steps=step, batch=B, epochs=round(step * B / len(Xt), 2), minutes=minutes, curve=curve,
                input="8 frames x [q_read 6, hand 1, cube estimate 3, age 1, valid 1, pad 2], 0.1 s apart",
                output="10 x [arm target - q_read (6), hand (1)]")
    BigPolicy.save(out, Ws, bs, gs, bes, x_mu, x_sd, y_mu, y_sd, K, ACT, HIST_N, HIST_STRIDE, info)
    pol = BigPolicy(out)
    with torch.no_grad():
        ref = net.eval()(Xv[:256]).numpy() * y_sd + y_mu
    got = pol.forward(Xva[:256])
    print(f"saved {out}: {step} steps, {info['epochs']} epochs, val {vl:.4f}, first-action error {vdeg:.2f} deg; "
          f"numpy export check max diff {np.abs(ref - got).max():.2e}", flush=True)


if __name__ == "__main__":
    main()
