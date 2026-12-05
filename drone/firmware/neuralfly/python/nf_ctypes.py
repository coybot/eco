"""ctypes binding to the Rust crate's cdylib, for parity checks against nf_ref.py."""
import ctypes
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
_EXT = ".dylib" if sys.platform == "darwin" else ".so"
LIB_PATH = os.path.join(HERE, "..", "rust", "target", "release", "libneuralfly" + _EXT)


class NfConfig(ctypes.Structure):
    _fields_ = [("lam", ctypes.c_float), ("q", ctypes.c_float), ("r", ctypes.c_float),
                ("p0", ctypes.c_float), ("a_max", ctypes.c_float), ("mode", ctypes.c_uint32)]


class NfState(ctypes.Structure):
    _fields_ = [("a", ctypes.c_float * 9), ("p", ctypes.c_float * 9), ("cfg", NfConfig),
                ("m", ctypes.c_uint32), ("n_updates", ctypes.c_uint32)]


def load(path=LIB_PATH):
    lib = ctypes.CDLL(path)
    fp = ctypes.POINTER(ctypes.c_float)
    lib.nf_init.argtypes = [ctypes.POINTER(NfState), ctypes.POINTER(NfConfig)]
    lib.nf_init.restype = ctypes.c_int32
    lib.nf_step.argtypes = [ctypes.POINTER(NfState), fp, fp, ctypes.c_float, fp]
    lib.nf_step.restype = ctypes.c_int32
    lib.nf_state_size.restype = ctypes.c_uint32
    lib.nf_weights_id.restype = ctypes.c_uint32
    assert lib.nf_state_size() == ctypes.sizeof(NfState)
    return lib


def run_sequence(lib, X, Y, dt, lam, q, r, p0, a_max, mode):
    st = NfState()
    assert lib.nf_init(ctypes.byref(st), ctypes.byref(NfConfig(lam, q, r, p0, a_max, mode))) == 0
    X = np.ascontiguousarray(X, dtype=np.float32)
    Y = np.ascontiguousarray(Y, dtype=np.float32)
    dts = np.broadcast_to(np.asarray(dt, dtype=np.float32), (len(X),))
    out = np.zeros((len(X), 3), dtype=np.float32)
    fp = ctypes.POINTER(ctypes.c_float)
    for t in range(len(X)):
        lib.nf_step(ctypes.byref(st), X[t].ctypes.data_as(fp), Y[t].ctypes.data_as(fp), float(dts[t]),
                    out[t].ctypes.data_as(fp))
    return out
