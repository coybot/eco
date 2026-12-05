"""Adaptation gains, shared by the parity check, offline replay and the SITL runs.

Continuous-time values (the crate discretises them: process noise q*dt, measurement
noise r/dt), so they do not depend on the 50 Hz step rate. Units: lam 1/s,
q (m/s^2)^2/s per coefficient, r (m/s^2)^2*s, a_max m/s^2.
They map onto the ArduPilot parameters NFLY_LAMBDA, NFLY_Q, NFLY_R, NFLY_ACC_MAX.
"""
MODE_NF, MODE_CONSTANT = 0, 1

# q chosen 2026-12-04 by `campaign.py tune` on a TRAINING wind (6 m/s, random path, 2 seeds):
# grid 0.01-100; the error falls until q ~ 5 and is flat above (q 5/20/100 within 1.5 %
# for both modes). Rule: the smallest q within 2 % of the grid's best -> 5 for both.
DEFAULTS = {
    MODE_NF: dict(lam=0.01, q=5.0, r=0.005, p0=1.0, a_max=8.0),
    MODE_CONSTANT: dict(lam=0.01, q=5.0, r=0.005, p0=1.0, a_max=8.0),
}
