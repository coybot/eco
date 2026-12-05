"""Rust (cdylib via ctypes) vs the Python reference on recorded data, both modes.

  python parity.py data/flights/*.npz        # recorded SITL flights (logs_to_npz.py)
  python parity.py                           # synthetic sequence only

Metric per flight and mode: max over time and axes of |rust - python|, divided by the
largest |python| output on that flight (relative to the signal scale). Pass: <= 1e-5.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import nf_ctypes  # noqa: E402
import nf_ref  # noqa: E402
from make_golden import synthetic  # noqa: E402

TOL = 1e-5


def compare(lib, X, Y, dt, cfg):
    py = nf_ref.run_sequence(X, Y, dt, **cfg)
    rs = nf_ctypes.run_sequence(lib, X, Y, dt, **cfg)
    scale = max(float(np.abs(py).max()), 1e-6)
    return float(np.abs(rs - py).max()) / scale, scale


def default_cfgs():
    from nf_params import DEFAULTS  # the gains the SITL evaluation uses
    out = []
    for mode in (nf_ref.MODE_NF, nf_ref.MODE_CONSTANT):
        d = DEFAULTS[mode]
        out.append(dict(lam=d["lam"], q=d["q"], r=d["r"], p0=d["p0"], a_max=d["a_max"], mode=mode))
    return out


def onboard_check(lib, path):
    """Rust replay on the logged features vs the prediction ArduPilot logged in flight (NFO.P*).
    Gains are taken from the flight's own parameters. Returns (rel_err, n_clamped, n)."""
    z = np.load(path)
    meta = json.loads(str(z["meta"]))
    from nf_params import DEFAULTS
    mode = int(meta.get("nfly_mode", 0))
    d = dict(DEFAULTS[mode])
    for kv in meta.get("param", []):
        k, v = kv.split("=")
        key = {"NFLY_LAMBDA": "lam", "NFLY_Q": "q", "NFLY_R": "r", "NFLY_ACC_MAX": "a_max"}.get(k)
        if key:
            d[key] = float(v)
    rs = nf_ctypes.run_sequence(lib, z["X"], z["Y"], z["dt"], d["lam"], d["q"], d["r"], d["p0"], d["a_max"], mode)
    rel = float(np.abs(rs - z["P"]).max() / max(float(np.abs(z["P"]).max()), 1e-6))
    return rel, int((z["status"] == 1).sum()), len(rs)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("data", nargs="*")
    ap.add_argument("--max-steps", type=int, default=0, help="truncate each flight (0 = all)")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    lib = nf_ctypes.load()
    seqs = [("synthetic", synthetic(2000))]
    for p in a.data:
        z = np.load(p)
        n = a.max_steps or len(z["X"])
        seqs.append((os.path.basename(os.path.dirname(os.path.abspath(p))) or p, (z["X"][:n], z["Y"][:n], z["dt"][:n])))
    worst, rows = 0.0, []
    for name, (X, Y, dt) in seqs:
        for cfg in default_cfgs():
            rel, scale = compare(lib, X, Y, dt, cfg)
            worst = max(worst, rel)
            rows.append(dict(seq=name, mode=cfg["mode"], steps=len(X), rel_err=rel, scale_mss=scale))
            print("%-40s mode %d steps %6d  max rel err %.2e (scale %.3f m/s^2)" % (name, cfg["mode"], len(X), rel, scale))
    print("worst %.2e -> %s (bar %.0e)" % (worst, "PASS" if worst <= TOL else "FAIL", TOL))
    onboard = []
    for p in a.data:
        z = np.load(p)
        if "P" in z and int(json.loads(str(z["meta"])).get("nfly_enable", 0)) == 1:
            rel, nclamp, n = onboard_check(lib, p)
            onboard.append(dict(seq=p, rel_err=rel, clamped=nclamp, steps=n))
            print("on-board vs Rust replay %-28s rel err %.2e (clamped %d of %d steps)" % (
                os.path.basename(os.path.dirname(os.path.abspath(p))), rel, nclamp, n))
    if onboard:
        print("on-board worst %.2e" % max(r["rel_err"] for r in onboard))
    if a.json:
        json.dump(dict(rows=rows, worst=worst, tol=TOL, onboard=onboard, weights_id="0x%08x" % lib.nf_weights_id()), open(a.json, "w"), indent=1)
    return 0 if worst <= TOL else 1


if __name__ == "__main__":
    sys.exit(main())
