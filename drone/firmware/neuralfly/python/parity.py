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
    if a.json:
        json.dump(dict(rows=rows, worst=worst, tol=TOL, weights_id="0x%08x" % lib.nf_weights_id()), open(a.json, "w"), indent=1)
    return 0 if worst <= TOL else 1


if __name__ == "__main__":
    sys.exit(main())
