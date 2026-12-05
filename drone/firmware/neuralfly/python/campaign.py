"""Batches of SITL flights: training-data collection, gain tuning and the evaluation.

Every flight goes to its own directory under --runs and is skipped when its result.json
exists, so an interrupted batch resumes where it stopped.

  python campaign.py collect   # NFLY_ENABLE 2 (log only), winds 0-10 m/s, fig-8 + random
  python campaign.py tune      # q grid for NF and NF-Constant on a TRAINING wind (6 m/s)
  python campaign.py eval      # the pass-bar matrix: 0/4/8/12 m/s + turbulence, 3 seeds, 3 arms
  python campaign.py report    # tables from the eval runs -> runs/eval/summary.json
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sitl_fly  # noqa: E402
from nf_params import DEFAULTS, MODE_CONSTANT, MODE_NF  # noqa: E402

TRAIN_WINDS = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
EVAL_WINDS = [0.0, 4.0, 8.0, 12.0]
EVAL_TURB = 1.0
EVAL_SEEDS = [0, 1, 2]
ARMS = {  # name -> (NFLY_ENABLE, NFLY_MODE, q override)
    "stock": (0, 0, None),
    "nf": (1, MODE_NF, None),
    "nfconst": (1, MODE_CONSTANT, None),
    # Secondary (not pass-bar) arms: both modes at a slow adaptation gain, where the
    # learned basis has to carry more of the prediction. Run with --arms nfslow nfconstslow.
    "nfslow": (1, MODE_NF, 0.05),
    "nfconstslow": (1, MODE_CONSTANT, 0.05),
}
PRIMARY_ARMS = ["stock", "nf", "nfconst"]


def gain_params(mode, q=None, r=None):
    d = DEFAULTS[mode]
    return ["NFLY_LAMBDA=%g" % d["lam"], "NFLY_Q=%g" % (d["q"] if q is None else q),
            "NFLY_R=%g" % (d["r"] if r is None else r), "NFLY_ACC_MAX=%g" % d["a_max"]]


def fly(common, out, extra):
    argv = ["--binary", common.binary, "--ap-dir", common.ap_dir, "--out", out,
            "--instance", str(common.instance), "--speedup", str(common.speedup)] + extra
    try:
        return sitl_fly.main(argv)
    except Exception as e:  # keep the batch going; the failure is recorded
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, "error.txt"), "a") as f:
            f.write("%r\n" % (e,))
        print("FAILED %s: %r" % (out, e))
        return 1


def collect(c):
    rng = np.random.default_rng(1234)
    for wi, w in enumerate(TRAIN_WINDS):
        for k in range(c.per_wind):
            wdir = float(rng.uniform(0, 360))
            turb = float(rng.choice([0.5, 1.0, 1.5]))
            name = "w%02d_%d" % (w, k)
            if k % 2 == 0:
                extra = ["--traj", "fig8", "--amp", "%.1f" % rng.uniform(8, 14), "--period", "%.1f" % rng.uniform(18, 30),
                         "--path-heading", "%.0f" % rng.uniform(0, 180), "--laps", "4", "--score-laps", "3"]
            else:
                extra = ["--traj", "random", "--duration", "150"]
            extra += ["--wind", str(w), "--wind-dir", "%.1f" % wdir, "--turb", str(turb),
                      "--seed", str(100 * wi + k), "--nfly-enable", "2"]
            fly(c, os.path.join(c.runs, "train", name), extra)


def tune(c):
    """Pick q per mode on a training wind and a random path (never the eval figure-8)."""
    for mode, arm in ((MODE_NF, "nf"), (MODE_CONSTANT, "nfconst")):
        for q in c.q_grid:
            for s in (0, 1):
                out = os.path.join(c.runs, "tune", "%s_q%g_s%d" % (arm, q, s))
                extra = ["--traj", "random", "--duration", "90", "--wind", "6", "--wind-dir", str(60 + 150 * s),
                         "--turb", "1.0", "--seed", str(500 + s), "--nfly-enable", "1", "--nfly-mode", str(mode)]
                for p in gain_params(mode, q=q):
                    extra += ["--param", p]
                fly(c, out, extra)
    for s in (0, 1):
        out = os.path.join(c.runs, "tune", "stock_s%d" % s)
        fly(c, out, ["--traj", "random", "--duration", "90", "--wind", "6", "--wind-dir", str(60 + 150 * s),
                     "--turb", "1.0", "--seed", str(500 + s), "--nfly-enable", "0"])


def eval_seed_conditions(seed):
    """Seed -> wind direction and figure-8 orientation (same for every arm)."""
    rng = np.random.default_rng(10_000 + seed)
    return float(rng.uniform(0, 360)), float(rng.uniform(0, 180))


def evaluate(c):
    for seed in EVAL_SEEDS:
        wdir, heading = eval_seed_conditions(seed)
        for w in EVAL_WINDS:
            for arm, (en, mode, q) in ARMS.items():
                if arm not in (c.arms or PRIMARY_ARMS):
                    continue
                out = os.path.join(c.runs, "eval", "w%02d_s%d_%s" % (w, seed, arm))
                extra = ["--traj", "fig8", "--wind", str(w), "--wind-dir", "%.1f" % wdir, "--turb", str(EVAL_TURB),
                         "--path-heading", "%.0f" % heading, "--seed", str(seed),
                         "--nfly-enable", str(en), "--nfly-mode", str(mode)]
                if en:
                    for p in gain_params(mode, q=q):
                        extra += ["--param", p]
                fly(c, out, extra)


def stockcheck(c):
    """Stock arm conditions flown with a binary built WITHOUT the Neural-Fly library
    (--binary pointing at it): checks that NFLY_ENABLE 0 flies like unpatched ArduPilot."""
    for seed in EVAL_SEEDS:
        wdir, heading = eval_seed_conditions(seed)
        for w in c.winds:
            out = os.path.join(c.runs, "stockcheck", "w%02d_s%d_stockbin" % (w, seed))
            fly(c, out, ["--traj", "fig8", "--wind", str(w), "--wind-dir", "%.1f" % wdir, "--turb", str(EVAL_TURB),
                         "--path-heading", "%.0f" % heading, "--seed", str(seed), "--stock-binary"])


def report(c):
    rows, pred = {}, {}
    base = os.path.join(c.runs, "eval")
    for d in sorted(os.listdir(base)):
        rj = os.path.join(base, d, "result.json")
        if not os.path.exists(rj):
            continue
        w, s, arm = d.split("_", 2)
        m = json.load(open(rj))["metrics"]
        rows.setdefault(int(w[1:]), {}).setdefault(arm, []).append((int(s[1:]), m["mean_h_m"], m["mean_3d_m"]))
        npz = os.path.join(base, d, "nfly.npz")
        if os.path.exists(npz):  # on-board prediction quality: prediction after step t vs residual at t+1
            z = np.load(npz)
            P, Y = z["P"], z["Y"]
            pred.setdefault(int(w[1:]), {}).setdefault(arm, []).append(
                (float(((P[:-1] - Y[1:]) ** 2).sum(1).mean()), float((Y ** 2).sum(1).mean()),
                 float(np.linalg.norm(z["F"][:, :2], axis=1).mean())))
    summary = {}
    print("%-6s %-9s %-26s %-26s %s" % ("wind", "arm", "mean horiz err (m)", "mean 3D err (m)", "ratio h / 3D vs stock"))
    for w in sorted(rows):
        st = rows[w].get("stock")
        st_h = np.mean([r[1] for r in st]) if st else float("nan")
        st_3 = np.mean([r[2] for r in st]) if st else float("nan")
        for arm in ARMS:
            if arm not in rows[w]:
                continue
            r = sorted(rows[w][arm])
            h = np.array([x[1] for x in r])
            d3 = np.array([x[2] for x in r])
            summary.setdefault(str(w), {})[arm] = dict(
                seeds=[x[0] for x in r], h=h.tolist(), d3=d3.tolist(), h_mean=float(h.mean()), h_std=float(h.std()),
                d3_mean=float(d3.mean()), d3_std=float(d3.std()), ratio_h=float(h.mean() / st_h), ratio_3d=float(d3.mean() / st_3))
            print("%-6d %-9s %.3f +- %.3f (n=%d)        %.3f +- %.3f              %.2f / %.2f" % (
                w, arm, h.mean(), h.std(), len(h), d3.mean(), d3.std(), h.mean() / st_h, d3.mean() / st_3))
    print("\non-board one-step prediction MSE (m/s^2)^2 [no-learning MSE], mean |horizontal feedforward| m/s^2")
    for w in sorted(pred):
        for arm, v in sorted(pred[w].items()):
            v = np.array(v)
            summary[str(w)][arm].update(pred_mse=float(v[:, 0].mean()), zero_mse=float(v[:, 1].mean()), ff_h_mean=float(v[:, 2].mean()))
            print("%-6d %-12s %.3f [%.2f]  |F_h| %.2f" % (w, arm, v[:, 0].mean(), v[:, 1].mean(), v[:, 2].mean()))
    json.dump(summary, open(os.path.join(base, "summary.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["collect", "tune", "eval", "stockcheck", "report"])
    ap.add_argument("--binary", default=os.environ.get("NFLY_SITL_BIN", ""))
    ap.add_argument("--ap-dir", default=os.environ.get("NFLY_AP_DIR", ""))
    ap.add_argument("--runs", default=os.path.join(HERE, "..", "runs"))
    ap.add_argument("--instance", type=int, default=2)
    ap.add_argument("--speedup", type=float, default=10)
    ap.add_argument("--per-wind", type=int, default=4)
    ap.add_argument("--q-grid", type=float, nargs="+", default=[0.01, 0.05, 0.2, 1.0])
    ap.add_argument("--arms", nargs="*", default=[])
    ap.add_argument("--winds", type=float, nargs="+", default=[0.0, 8.0])
    c = ap.parse_args()
    if c.cmd != "report" and not (c.binary and c.ap_dir):
        ap.error("--binary/--ap-dir (or NFLY_SITL_BIN/NFLY_AP_DIR) are required")
    {"collect": collect, "tune": tune, "eval": evaluate, "stockcheck": stockcheck, "report": report}[c.cmd](c)


if __name__ == "__main__":
    main()
