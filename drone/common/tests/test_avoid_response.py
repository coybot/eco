"""avoid_eval's fitted-response diagnostic == sitl_step_response's fitted model."""
import sys
from pathlib import Path

import numpy as np
import pytest

_training = Path(__file__).resolve().parents[2] / "training"


def test_response_matches_fitted_step_model():
    sys.path.insert(0, str(_training))
    try:
        import sitl_step_response as ssr
        from avoid_eval import Response, SITL_RESPONSE
    finally:
        sys.path.remove(str(_training))

    class S:
        pos = np.zeros(3)
        vel = np.zeros(3)
        yaw = 0.0

    sim, resp = S(), Response()
    dt, n = 0.1, 60
    u = np.where((np.arange(n) >= 5) & (np.arange(n) < 35), 2.0, 0.0)      # fwd step, 3 s
    vx = [0.0]
    for k in range(n):
        resp.advance(sim, np.array([u[k], 0.0, 0.5 * u[k]]), 0.0, dt)
        vx.append(sim.vel[0])
    p = SITL_RESPONSE
    t = np.arange(n * 5 + 1) * 0.02
    uh = np.repeat(u, 5)
    ref = ssr.simulate(t, np.r_[uh, uh[-1]], 0.0, p["delay_h"], p["tau_h"], p["a_max_h"], p["j_max_h"])
    assert np.abs(np.array(vx) - ref[::5]).max() < 0.12          # within one 20 ms step of delay
    assert max(vx) == pytest.approx(2.0, abs=0.05)
    assert sim.pos[1] == 0.0 and sim.vel[2] < 0.05                # vertical back near zero
