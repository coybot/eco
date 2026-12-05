"""Train the Neural-Fly basis phi with DAIML (domain-adversarially invariant meta-learning),
implemented from the paper's description (O'Connell et al., Science Robotics 2022, Sec. 2-3
and Algorithm 1), not from the authors' code.

Data: one "condition" per SITL training flight (constant mean wind vector), from
runs/train/*/nfly.npz (logs_to_npz.py). x = 11 features, y = residual acceleration (m/s^2).

Per step (Algorithm 1 without the adversarial term):
  * pick a condition; draw an adaptation batch (K) and a training batch (B) from disjoint
    splits of that flight;
  * a* = least squares of Y_K on [phi(X_K), 1] (ridge 1e-3), Frobenius norm clipped to gamma;
  * loss = MSE([phi(X_B), 1] a*, Y_B); Adam step on phi (gradients flow through a*);
  * spectral normalisation: every weight matrix's largest singular value clipped to SN.
The adversarial discriminator term (alpha) is OFF: T7 found it made no measurable
difference on the authors' data (the discriminator never learned to separate winds).

Validation: held-out flights, causal online replay with the deployed Kalman/RLS gains
(nf_params.DEFAULTS); one-step-ahead MSE of the prediction made after step t against
y[t+1]. Reported for NF, NF-Constant and zero (no learning). Selection is by validation only.

  python train_daiml.py --out data/basis              # -> data/basis/basis.npz, train_report.json
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np
import torch
import torch.nn as nn

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from nf_params import DEFAULTS, MODE_CONSTANT, MODE_NF  # noqa: E402


def load_flights(pattern):
    flights = []
    for p in sorted(glob.glob(pattern)):
        z = np.load(p)
        meta = json.loads(str(z["meta"]))
        flights.append(dict(name=os.path.basename(os.path.dirname(p)), X=z["X"].astype(np.float64),
                            Y=z["Y"].astype(np.float64), dt=z["dt"].astype(np.float64), meta=meta))
    return flights


class Phi(nn.Module):
    def __init__(self, sizes=(11, 50, 60, 50, 2)):
        super().__init__()
        self.layers = nn.ModuleList(nn.Linear(i, o) for i, o in zip(sizes[:-1], sizes[1:]))

    def forward(self, x):
        for l in self.layers[:-1]:
            x = torch.relu(l(x))
        out = self.layers[-1](x)
        return torch.cat([out, torch.ones(len(out), 1, dtype=out.dtype)], dim=1)


def spectral_clip_(net, sn):
    with torch.no_grad():
        for l in net.layers:
            s = torch.linalg.matrix_norm(l.weight, ord=2)
            if s > sn:
                l.weight.mul_(sn / s)


def train(flights, seed, epochs, K=64, B=256, lr=5e-4, sn=2.0, gamma=50.0, ridge=1e-3):
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    Xall = np.vstack([f["X"] for f in flights])
    mean, std = Xall.mean(0), np.maximum(Xall.std(0), 1e-3)
    data = []
    for f in flights:
        Xn = torch.tensor((f["X"] - mean) / std, dtype=torch.float32)
        Y = torch.tensor(f["Y"], dtype=torch.float32)
        idx = rng.permutation(len(Xn))
        cut = len(idx) * 2 // 3
        data.append((Xn, Y, idx[:cut], idx[cut:]))
    phi = Phi()
    opt = torch.optim.Adam(phi.parameters(), lr=lr)
    hist = []
    for ep in range(epochs):
        tot = 0.0
        for i in rng.permutation(len(data)):
            Xn, Y, tr, ad = data[i]
            kb = rng.choice(ad, K, replace=False)
            bb = rng.choice(tr, min(B, len(tr)), replace=False)
            Pk = phi(Xn[kb])
            A = torch.linalg.solve(Pk.T @ Pk + ridge * torch.eye(Pk.shape[1]), Pk.T @ Y[kb])
            nA = torch.linalg.matrix_norm(A)
            if nA > gamma:
                A = A / nA * gamma
            loss = ((phi(Xn[bb]) @ A - Y[bb]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            spectral_clip_(phi, sn)
            tot += float(loss.detach())
        hist.append(tot / len(data))
        if ep % 100 == 0 or ep == epochs - 1:
            print("seed %d epoch %4d loss %.4f" % (seed, ep, hist[-1]), flush=True)
    return phi, mean, std, hist


def basis_np(phi, mean, std, X):
    with torch.no_grad():
        return phi(torch.tensor((X - mean) / std, dtype=torch.float32)).numpy().astype(np.float64)


def online_replay(Phi, Y, dt, lam, q, r, p0):
    """Same discrete law as the crate (float64). Returns predictions after each step's update."""
    T, m = Phi.shape
    a = np.zeros((m, 3))
    P = p0 * np.eye(m)
    out = np.zeros((T, 3))
    for t in range(T):
        d = max(1.0 - lam * dt[t], 0.0)
        a *= d
        P = P * d * d + q * dt[t] * np.eye(m)
        f = Phi[t]
        pf = P @ f
        s = r / dt[t] + f @ pf
        a += np.outer(pf / s, Y[t] - f @ a)
        P -= np.outer(pf, pf) / s
        P = 0.5 * (P + P.T)
        out[t] = f @ a
    return out


def one_step_mse(pred, Y):
    return float(((pred[:-1] - Y[1:]) ** 2).sum(1).mean())


def validate(phi, mean, std, flights):
    rows = []
    for f in flights:
        dnf, dc = DEFAULTS[MODE_NF], DEFAULTS[MODE_CONSTANT]
        P_nf = online_replay(basis_np(phi, mean, std, f["X"]), f["Y"], f["dt"], dnf["lam"], dnf["q"], dnf["r"], dnf["p0"])
        P_c = online_replay(np.ones((len(f["X"]), 1)), f["Y"], f["dt"], dc["lam"], dc["q"], dc["r"], dc["p0"])
        rows.append(dict(flight=f["name"], wind=f["meta"].get("wind"), traj=f["meta"].get("traj"),
                         zero=float((f["Y"][1:] ** 2).sum(1).mean()), nf=one_step_mse(P_nf, f["Y"]),
                         nfconst=one_step_mse(P_c, f["Y"])))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(HERE, "..", "runs", "train", "*", "nfly.npz"))
    ap.add_argument("--out", default=os.path.join(HERE, "..", "data", "basis"))
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--epochs", type=int, default=1500)
    ap.add_argument("--val-suffix", default="_3", help="flights whose name ends with this are held out")
    a = ap.parse_args()
    torch.set_num_threads(4)
    flights = load_flights(a.data)
    tr = [f for f in flights if not f["name"].endswith(a.val_suffix)]
    va = [f for f in flights if f["name"].endswith(a.val_suffix)]
    print("train flights %d (%d samples), validation %d" % (len(tr), sum(len(f["X"]) for f in tr), len(va)))
    os.makedirs(a.out, exist_ok=True)
    report = dict(train=[f["name"] for f in tr], val=[f["name"] for f in va], seeds={})
    best = None
    for seed in a.seeds:
        t0 = time.time()
        phi, mean, std, hist = train(tr, seed, a.epochs)
        rows = validate(phi, mean, std, va)
        score = float(np.mean([r["nf"] for r in rows]))
        report["seeds"][seed] = dict(val=rows, val_nf_mean=score, val_nfconst_mean=float(np.mean([r["nfconst"] for r in rows])),
                                     val_zero_mean=float(np.mean([r["zero"] for r in rows])),
                                     final_loss=hist[-1], train_s=time.time() - t0)
        print("seed %d: val one-step MSE NF %.4f, NF-Constant %.4f, zero %.4f (m/s^2)^2" % (
            seed, score, report["seeds"][seed]["val_nfconst_mean"], report["seeds"][seed]["val_zero_mean"]))
        if best is None or score < best[0]:
            best = (score, seed, phi, mean, std)
    score, seed, phi, mean, std = best
    report["selected_seed"] = seed
    W = {"W%d" % (i + 1): l.weight.detach().numpy() for i, l in enumerate(phi.layers)}
    W.update({"b%d" % (i + 1): l.bias.detach().numpy() for i, l in enumerate(phi.layers)})
    note = "DAIML basis (alpha=0), SITL ArduCopter 4.7.1 training flights %d, seed %d, epochs %d" % (len(tr), seed, a.epochs)
    np.savez(os.path.join(a.out, "basis.npz"), mean=mean, std=std, note=note, **W)
    json.dump(report, open(os.path.join(a.out, "train_report.json"), "w"), indent=1)
    print("selected seed %d -> %s" % (seed, os.path.join(a.out, "basis.npz")))


if __name__ == "__main__":
    main()
