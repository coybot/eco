# Neural-Fly wind adaptation in ArduCopter 4.7.1 SITL: results

## Protocol (fixed before any evaluation flight, 2026-12-04)

**Pass bars** (from `edge-models/PLAN-aircraft.md`):

- NF mean tracking error ≤ 0.8 × stock at 8 and 12 m/s.
- NF never worse than 1.05 × stock at 0 m/s.
- NF vs NF-Constant is reported either way.
- Rust crate: `cargo test` passes. It matches the Python reference within 1e-5 relative.
  It builds for `thumbv7em-none-eabihf` if that target is installed.

**Simulator.** ArduCopter 4.7.1 (dbe79216) SITL with the patch series. Model `x` (an X quad, `FRAME_TYPE 1`).
Settings: ArduPilot's `copter.parm`, then `sitl/neuralfly_sitl.parm`, then per-run wind and NFLY parameters.

- `ATC_ANGLE_MAX 45` applies to every arm. At the default 30° the SITL quad cannot hold position in a 12 m/s
  wind: a stock smoke flight saturated at 30° and drifted 94 m. That flight was a test-setup check, not an
  evaluation flight.
- Wind: `SIM_WIND_T 1` keeps the wind constant with altitude.
- Turbulence: `SIM_WIND_TURB 1.0` m/s in every evaluation condition.

**Arms** (one binary):

| Arm | Settings |
|---|---|
| stock | `NFLY_ENABLE 0` |
| NF | `NFLY_ENABLE 1`, `NFLY_MODE 0` (learned basis) |
| NF-Constant | `NFLY_ENABLE 1`, `NFLY_MODE 1` |

Gains come from `python/nf_params.py`. They are chosen on a *training* wind before evaluation (see Tuning).

**Path.** The aircraft flies in GUIDED at 20 m.

- It holds 10 s at the start point.
- It then flies a figure-8 for 3 laps:
  - horizontal lemniscate of 12 m × 6 m (half-widths);
  - ±1 m vertical swing;
  - 24 s period, peak speed about 4.4 m/s.
- The path is streamed as SET_POSITION_TARGET_LOCAL_NED (position, velocity, acceleration, fixed yaw) at
  20 Hz of vehicle time.
- Per seed, a seeded RNG fixes the wind direction and the figure-8 orientation. Every arm gets the same values.
- Seeds: 0, 1, 2. Winds: 0, 4, 8 and 12 m/s.
- **12 m/s is outside the training winds (0 to 10 m/s).**

**Metric.**

- e(t) = p_est(t) − p_cmd(t):
  - p_est is the EKF position (LOCAL_POSITION_NED at 50 Hz);
  - p_cmd is the analytic commanded figure-8 at the same vehicle time.
- **Mean horizontal error** is the mean |e_NE|. **Mean 3D error** is the mean |e_NED|.
- Both are taken over laps 2 and 3 (48 s). The first lap is warm-up.
- A condition's value is the mean over its 3 seeds.
- The pass bar uses the mean horizontal error. The 3D error is reported beside it.

## Results

(filled in after the runs)
