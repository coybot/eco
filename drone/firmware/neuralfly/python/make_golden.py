"""Golden step-by-step fixture for the Rust unit tests (rust/testdata/golden.nfg).

Runs the Python reference over a sequence of (x, y, dt) and stores inputs and expected
outputs. The sequence comes from a recorded SITL flight (--data, an .npz written by
logs_to_npz.py) or, without --data, from a synthetic random walk.
Regenerate whenever weights.rs changes (the justfile's `export` recipe does).

File layout (little-endian): b"NFG1", u32 n_cases, then per case: u32 mode, f32 lambda,
q, r, p0, a_max, u32 n_steps, then per step: f32 x[11], y[3], dt, out[3], i32 status.
"""
import argparse
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import nf_ref  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "rust", "testdata", "golden.nfg")

CASES = [
    # mode, lambda, q, r, p0, a_max
    (nf_ref.MODE_NF, 0.01, 0.5, 0.05, 1.0, 0.0),
    (nf_ref.MODE_CONSTANT, 0.01, 2.0, 0.05, 1.0, 0.0),
    (nf_ref.MODE_NF, 0.01, 0.5, 0.05, 1.0, 0.3),  # exercises the clamp
]


def synthetic(n, seed=0):
    rng = np.random.default_rng(seed)
    X = np.zeros((n, 11))
    v = np.cumsum(rng.normal(0, 0.1, (n, 3)), axis=0)
    q = rng.normal(0, 0.05, (n, 4)) + np.array([1, 0, 0, 0])
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    mot = 0.4 + 0.05 * rng.standard_normal((n, 4))
    X[:, :3], X[:, 3:7], X[:, 7:] = v, q, mot
    Y = -0.2 * v + rng.normal(0, 0.3, (n, 3)) + np.array([0.5, -0.3, 0.1])
    dt = np.full(n, 0.02)
    dt[n // 2] = 0.7  # one out-of-range step: must return NF_BAD_INPUT and leave the state alone
    return X.astype(np.float32), Y.astype(np.float32), dt.astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", help="npz with X, Y, dt from logs_to_npz.py")
    ap.add_argument("--n", type=int, default=400)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--out", default=OUT)
    a = ap.parse_args()
    if a.data:
        z = np.load(a.data)
        s = slice(a.start, a.start + a.n)
        X, Y, dt = z["X"][s].astype(np.float32), z["Y"][s].astype(np.float32), z["dt"][s].astype(np.float32)
    else:
        X, Y, dt = synthetic(a.n)
    buf = [b"NFG1", struct.pack("<I", len(CASES))]
    for mode, lam, q, r, p0, amax in CASES:
        nf = nf_ref.NfRef(lam, q, r, p0, amax, mode)
        buf.append(struct.pack("<I5fI", mode, lam, q, r, p0, amax, len(X)))
        for t in range(len(X)):
            st, out = nf.step(X[t], Y[t], dt[t])
            buf.append(np.concatenate([X[t], Y[t], [dt[t]], out]).astype("<f4").tobytes())
            buf.append(struct.pack("<i", st))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "wb") as f:
        f.write(b"".join(buf))
    print("wrote %s (%d steps x %d cases, %s)" % (a.out, len(X), len(CASES), a.data or "synthetic"))


if __name__ == "__main__":
    main()
