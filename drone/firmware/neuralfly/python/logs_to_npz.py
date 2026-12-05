"""Extract the Neural-Fly training/replay data (NFI + NFO messages) from a dataflash log.

Writes an .npz with X (T,11) features, Y (T,3) measured residual acceleration (NED, m/s^2),
dt (T,) step lengths, P (T,3) the on-board prediction, F (T,3) applied feedforward,
status (T,), t_us (T,) and the run's metadata (wind etc. from result.json when present).
Only steps taken in flight (status != 2) are kept.

  python logs_to_npz.py runs/<run>            -> runs/<run>/nfly.npz
"""
import argparse
import json
import os
import sys

import numpy as np
from pymavlink import DFReader


def extract(bin_path):
    log = DFReader.DFReader_binary(bin_path, zero_time_base=True)
    nfi, nfo = {}, {}
    while True:
        m = log.recv_match(type=["NFI", "NFO"])
        if m is None:
            break
        d = m.to_dict()
        (nfi if m.get_type() == "NFI" else nfo)[d["TimeUS"]] = d
    ts = sorted(set(nfi) & set(nfo))
    X = np.array([[nfi[t][k] for k in ("VN", "VE", "VD", "Q1", "Q2", "Q3", "Q4", "M1", "M2", "M3", "M4")] for t in ts])
    Y = np.array([[nfo[t][k] for k in ("RN", "RE", "RD")] for t in ts])
    P = np.array([[nfo[t][k] for k in ("PN", "PE", "PD")] for t in ts])
    F = np.array([[nfo[t][k] for k in ("FN", "FE", "FD")] for t in ts])
    st = np.array([nfo[t]["St"] for t in ts])
    thr = np.array([[nfo[t]["Thr"], nfo[t]["ThH"]] for t in ts])
    t_us = np.array(ts, dtype=np.int64)
    dt = np.r_[0.02, np.diff(t_us) * 1e-6]
    keep = st != 2
    return dict(X=X[keep], Y=Y[keep], P=P[keep], F=F[keep], status=st[keep], thr=thr[keep],
                t_us=t_us[keep], dt=dt[keep])


def find_bin(run_dir):
    logs = os.path.join(run_dir, "logs")
    bins = sorted(f for f in os.listdir(logs) if f.endswith(".BIN"))
    return os.path.join(logs, bins[-1])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args(argv)
    for r in a.runs:
        out = os.path.join(r, "nfly.npz")
        if os.path.exists(out):
            continue
        try:
            d = extract(find_bin(r))
        except (OSError, IndexError, ValueError) as e:
            print("%s: skipped (%r)" % (r, e))
            continue
        if len(d["X"]) == 0:
            print("%s: no NFI/NFO data" % r)
            continue
        meta = {}
        rj = os.path.join(r, "result.json")
        if os.path.exists(rj):
            meta = json.load(open(rj))["args"]
        np.savez_compressed(out, meta=json.dumps(meta), **d)
        print("%s: %d steps" % (out, len(d["X"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
