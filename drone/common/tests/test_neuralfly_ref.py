"""Neural-Fly reference (drone/firmware/neuralfly/python/nf_ref.py): the Python twin of the
Rust crate that runs inside ArduPilot. Python 3.8 syntax; needs numpy only."""
import os
import sys

import pytest

np = pytest.importorskip("numpy")

REF_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "firmware", "neuralfly", "python")
sys.path.insert(0, os.path.abspath(REF_DIR))
import nf_ref  # noqa: E402


def _x():
    return np.array([1.0, -0.5, 0.2, 1.0, 0.0, 0.0, 0.0, 0.4, 0.42, 0.38, 0.41], dtype=np.float32)


def test_weights_file_parses_and_crc_matches_its_id():
    w = nf_ref.load_weights_rs()
    assert w["W1"].shape == (w["H1"], nf_ref.DIM_X)
    assert w["W4"].shape == (w["DIM_PHI"], w["H3"])
    tensors = []
    for i in range(1, 5):
        tensors += [w["W%d" % i], w["B%d" % i]]
    assert nf_ref.weights_crc(tensors) == w["WEIGHTS_ID"]


def test_basis_has_constant_last_element():
    phi = nf_ref.basis(_x(), nf_ref.load_weights_rs())
    assert phi.dtype == np.float32
    assert phi[-1] == 1.0


def test_constant_mode_learns_a_constant_residual():
    nf = nf_ref.NfRef(0.01, 2.0, 0.05, 1.0, 0.0, nf_ref.MODE_CONSTANT)
    y = np.array([1.5, -0.7, 0.3], dtype=np.float32)
    for _ in range(500):
        st, out = nf.step(_x(), y, 0.02)
    assert st == nf_ref.NF_OK
    assert np.allclose(out, y, atol=0.02)


def test_bad_input_leaves_state_alone():
    nf = nf_ref.NfRef(0.01, 0.5, 0.05, 1.0, 0.0, nf_ref.MODE_NF)
    nf.step(_x(), np.ones(3, dtype=np.float32), 0.02)
    a = nf.a.copy()
    x = _x()
    x[0] = np.nan
    st, out = nf.step(x, np.zeros(3, dtype=np.float32), 0.02)
    assert st == nf_ref.NF_BAD_INPUT and not out.any()
    st, _ = nf.step(_x(), None, nf_ref.DT_MAX * 2)
    assert st == nf_ref.NF_BAD_INPUT
    assert np.array_equal(nf.a, a)


def test_clamp():
    nf = nf_ref.NfRef(0.01, 2.0, 0.05, 1.0, 0.5, nf_ref.MODE_CONSTANT)
    for _ in range(500):
        st, out = nf.step(_x(), np.array([3.0, 4.0, 0.0], dtype=np.float32), 0.02)
    assert st == nf_ref.NF_CLAMPED
    assert abs(float(np.linalg.norm(out)) - 0.5) < 1e-5
