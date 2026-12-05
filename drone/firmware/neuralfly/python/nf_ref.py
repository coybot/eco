"""Python reference of the Rust crate (rust/src/lib.rs), float32 throughout.

Same features, same basis, same discrete Kalman/RLS adaptation, same clamp and the same
operation order, so the two can be compared step by step (1e-5 relative bar).
Weights are read from the generated rust/src/weights.rs, the single source of truth.
Python 3.8 compatible; needs numpy only.
"""
import os
import re
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WEIGHTS_RS = os.path.join(HERE, "..", "rust", "src", "weights.rs")

DIM_X, DIM_Y = 11, 3
MODE_NF, MODE_CONSTANT = 0, 1
NF_OK, NF_CLAMPED, NF_BAD_INPUT, NF_DIVERGED = 0, 1, -1, -2
DT_MAX = 0.5
F = np.float32

_ARRAY_RE = re.compile(r"pub const (\w+): \[[^=]+= \[(.*?)\];\n", re.S)
_INT_RE = re.compile(r"pub const (\w+): (?:usize|u32) = (\w+);")


def load_weights_rs(path=WEIGHTS_RS):
    """Parse weights.rs -> dict(W1..W4 (out, in), B1..B4, DIM_PHI, WEIGHTS_ID)."""
    text = open(path).read()
    out = {}
    for name, val in _INT_RE.findall(text):
        out[name] = int(val, 0)
    for name, body in _ARRAY_RE.findall(text):
        nums = np.array([float(v) for v in re.findall(r"[-+]?[0-9.]+(?:e[-+]?[0-9]+)?", body)], dtype=F)
        out[name] = nums
    for i, (h_in, h_out) in enumerate(_layer_dims(out), start=1):
        out["W%d" % i] = out["W%d" % i].reshape(h_out, h_in)
        out["B%d" % i] = out["B%d" % i].reshape(h_out)
    return out


def _layer_dims(w):
    dims = [DIM_X, w["H1"], w["H2"], w["H3"], w["DIM_PHI"]]
    return list(zip(dims[:-1], dims[1:]))


def weights_crc(tensors):
    """CRC32 over the float32 little-endian bytes of W1,B1,...,W4,B4 in order."""
    crc = 0
    for t in tensors:
        crc = zlib.crc32(np.ascontiguousarray(t, dtype="<f4").tobytes(), crc)
    return crc & 0xFFFFFFFF


def _dense(W, b, x):
    # Sequential sum in float32, like the Rust loop (accumulate from 0, add bias last).
    acc = np.zeros(W.shape[0], dtype=F)
    for j in range(W.shape[1]):
        acc = (acc + W[:, j] * x[j]).astype(F)
    return (acc + b).astype(F)


def basis(x, w):
    """phi(x): ReLU MLP (normalisation folded into W1) plus a constant 1."""
    h = np.asarray(x, dtype=F)
    for i in (1, 2, 3):
        h = np.maximum(_dense(w["W%d" % i], w["B%d" % i], h), F(0))
    out = _dense(w["W4"], w["B4"], h)
    return np.concatenate([out, np.ones(1, dtype=F)]).astype(F)


def basis_batch(X, w):
    """Vectorised basis for training/analysis (not bit-matched to Rust)."""
    h = np.asarray(X, dtype=F)
    for i in (1, 2, 3):
        h = np.maximum(h @ w["W%d" % i].T + w["B%d" % i], 0)
    out = h @ w["W4"].T + w["B4"]
    return np.concatenate([out, np.ones((len(h), 1), dtype=F)], axis=1)


class NfRef(object):
    def __init__(self, lam, q, r, p0, a_max, mode, weights=None):
        assert lam >= 0 and q >= 0 and r > 0 and p0 > 0 and mode in (MODE_NF, MODE_CONSTANT)
        self.lam, self.q, self.r, self.p0, self.a_max = F(lam), F(q), F(r), F(p0), F(a_max)
        self.mode = mode
        self.w = weights if weights is not None else (load_weights_rs() if mode == MODE_NF else None)
        self.m = 1 if mode == MODE_CONSTANT else self.w["DIM_PHI"] + 1
        self.reset()

    def reset(self):
        self.a = np.zeros((self.m, DIM_Y), dtype=F)
        self.P = (np.eye(self.m) * self.p0).astype(F)
        self.n_updates = 0

    def features(self, x):
        if self.mode == MODE_CONSTANT:
            return np.ones(1, dtype=F)
        return basis(x, self.w)

    def step(self, x, y, dt):
        """Returns (status, out[3]). y=None: predict only."""
        dt = F(dt)
        zero = np.zeros(DIM_Y, dtype=F)
        x = np.asarray(x, dtype=F)
        if not (dt > 0 and dt <= DT_MAX) or not np.all(np.isfinite(x)) or (y is not None and not np.all(np.isfinite(y))):
            return NF_BAD_INPUT, zero
        m = self.m
        phi = self.features(x)
        d = F(1) - self.lam * dt
        if d < 0:
            d = F(0)
        qd = self.q * dt
        with np.errstate(over="ignore", invalid="ignore"):
            self.a = (self.a * d).astype(F)
            self.P = (self.P * (d * d)).astype(F)
            self.P[np.diag_indices(m)] = (self.P[np.diag_indices(m)] + qd).astype(F)
            if y is not None:
                y = np.asarray(y, dtype=F)
                pphi = np.zeros(m, dtype=F)
                for i in range(m):
                    acc = F(0)
                    for j in range(m):
                        acc = F(acc + self.P[i, j] * phi[j])
                    pphi[i] = acc
                s = F(self.r / dt)
                for i in range(m):
                    s = F(s + phi[i] * pphi[i])
                e = np.zeros(DIM_Y, dtype=F)
                for k in range(DIM_Y):
                    pred = F(0)
                    for i in range(m):
                        pred = F(pred + phi[i] * self.a[i, k])
                    e[k] = F(y[k] - pred)
                for i in range(m):
                    gain = F(pphi[i] / s)
                    for k in range(DIM_Y):
                        self.a[i, k] = F(self.a[i, k] + gain * e[k])
                for i in range(m):
                    for j in range(m):
                        self.P[i, j] = F(self.P[i, j] - F(pphi[i] * pphi[j]) / s)
                for i in range(m):
                    for j in range(i + 1, m):
                        v = F(F(0.5) * F(self.P[i, j] + self.P[j, i]))
                        self.P[i, j] = v
                        self.P[j, i] = v
                self.n_updates += 1
        if not (np.all(np.isfinite(self.a)) and np.all(np.isfinite(self.P)) and np.all(np.diag(self.P) > 0)):
            self.reset()
            return NF_DIVERGED, zero
        out = np.zeros(DIM_Y, dtype=F)
        for k in range(DIM_Y):
            acc = F(0)
            for i in range(m):
                acc = F(acc + phi[i] * self.a[i, k])
            out[k] = acc
        if self.a_max > 0:
            n2 = F(F(F(out[0] * out[0]) + F(out[1] * out[1])) + F(out[2] * out[2]))
            if n2 > self.a_max * self.a_max:
                out = (out * F(self.a_max / np.sqrt(n2))).astype(F)
                return NF_CLAMPED, out
        return NF_OK, out


def run_sequence(X, Y, dt, **cfg):
    """Run the reference over a recorded sequence. dt: scalar or array. Returns (T,3) predictions."""
    nf = NfRef(**cfg)
    dts = np.broadcast_to(np.asarray(dt, dtype=F), (len(X),))
    out = np.zeros((len(X), DIM_Y), dtype=F)
    for t in range(len(X)):
        _, out[t] = nf.step(X[t], Y[t], dts[t])
    return out
