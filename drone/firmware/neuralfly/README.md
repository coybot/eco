# Neural-Fly wind adaptation for ArduCopter (Cube Orange, ArduCopter 4.7.1)

This adds online wind adaptation to the quadcopter's stock firmware, ArduCopter 4.7.1 (dbe79216). It follows
Neural-Fly (O'Connell et al., *Science Robotics* 7(66), eabm6597, 2022). The code here was written from the
paper. It does not copy the authors' code, which is licensed for personal or educational use only.

- **Off by default.** `NFLY_ENABLE 0` leaves the vehicle stock.
- **Simulation only so far.** Flashing it to the aircraft needs the user's OK.
- **The trained basis is SITL-only.** It has learned the simulator's drag model. A real basis needs real flight logs:
  1. Fly with `NFLY_ENABLE 2`.
  2. Run `logs_to_npz.py`.
  3. Run `train_daiml.py`.

## Licence

- `ardupilot-patches/` modifies ArduPilot. ArduPilot is GPL-3.0, so these patches are GPL-3.0 too, not Apache-2.0
  like the rest of this repository. Firmware built with them is GPL-3.0.
- `rust/` (the `neuralfly` crate), `python/`, `scripts/` and `sitl/` are Apache-2.0, as is the rest of this
  repository. Apache-2.0 code can be linked into GPL-3.0 firmware.

## How it works

```
IMU specific force (NED) ─┐
throttle_out / hover · g ─┤ residual acceleration r (m/s², NED), averaged over 20 ms
                          ▼
 x = [v_NED, q, 4 motor thrusts] ──► Rust neuralfly (50 Hz): phi(x) = [MLP(x), 1]
                                      a ← Kalman/RLS update with (phi(x), r)
                                      r̂ = phi(x)ᵀ a, |r̂| ≤ NFLY_ACC_MAX
                                                │ slew ≤ NFLY_SLEW
                                                ▼
 AC_PosControl: horizontal accel target −= r̂_NE ; thrust += r̂_D · hover/g
```

- **Residual as acceleration.** ArduPilot does not know the mass, so the residual is an acceleration:
  - r = f_NED + g · throttle_out / throttle_hover · z_body.
  - f_NED is `AP_AHRS::get_accel_ef()`, the IMU specific force rotated to NED.
  - z_body is the body z axis in NED.
  - Deviation: the plan named `get_throttle()`. This uses `get_throttle_out()`, the thrust actually output after
    mixing and saturation, in the same normalised units as `get_throttle_hover()`.
- **Horizontal feedforward.** The prediction is subtracted from the horizontal acceleration target before the
  lean-angle limit. So `ATC_ANGLE_MAX` still bounds the tilt.
- **Vertical feedforward.** This goes into thrust, not into the acceleration target. The vertical acceleration
  PID already measures acceleration, and the residual is part of that measurement.
- **Adaptation law.** This is the Kalman/RLS form of the paper's composite law, prediction term only.
  - Continuous gains (`NFLY_LAMBDA`, `NFLY_Q`, `NFLY_R`) are discretised as process noise q·dt and measurement noise r/dt.
  - The paper's tracking-error term (P·phi·s) is left out. ArduPilot's velocity-loop integrator already does that job.
- **NF-Constant** (`NFLY_MODE 1`) uses phi = 1. That makes it a pure adaptive disturbance observer.

## Layout

| Path | What |
|---|---|
| `rust/` | `no_std` f32 crate with a C ABI (`include/neuralfly.h`): `nf_init`, `nf_reset`, `nf_step`, `nf_basis`, `nf_weights_id`. `src/weights.rs` is generated. `testdata/golden.nfg` is the Python reference's output on a recorded flight. |
| `python/nf_ref.py` | Python reference, float32, same operation order as the crate. |
| `python/parity.py` | Runs the Rust cdylib (ctypes) against the reference on recorded flights. Bar: 1e-5 relative. |
| `python/export_weights.py` | `basis.npz` → `rust/src/weights.rs`. The input normalisation is folded into layer 1. |
| `python/train_daiml.py` | DAIML training of phi, written from the paper. The adversarial term is off. |
| `python/sitl_fly.py`, `campaign.py` | SITL flights (figure-8 / random waypoints in wind), data collection, tuning, evaluation, report. |
| `python/logs_to_npz.py` | Dataflash `NFI`/`NFO` messages → npz. |
| `ardupilot-patches/` | `0001`–`0004` against dbe79216: the AC_NeuralFly library, the AC_PosControl hook, Copter params and loop hook, waf linking. `mac-build-only/` holds a separate Xcode 27 link fix. It is not part of the feature. |
| `scripts/build_ardupilot.sh` | Clones ArduPilot at dbe79216 and applies the patches. Builds the Rust library (or takes a prebuilt one) and the firmware: `sitl`, `CubeOrange`, `all`, or `<board>-stock`. |
| `sitl/neuralfly_sitl.parm` | SITL settings for the runs. |
| `RESULTS.md` | Protocol and measured results. |

## Parameters (`NFLY_`)

| Name | Default | Meaning |
|---|---|---|
| `ENABLE` | 0 | 0 off (stock); 1 adapt and apply feedforward; 2 adapt and log only |
| `MODE` | 0 | 0 learned basis (NF); 1 constant (NF-Constant) |
| `LAMBDA` | 0.01 1/s | forgetting rate |
| `Q` | 5 | process noise (higher adapts faster); tuned in SITL on a training wind |
| `R` | 0.005 | measurement noise (higher adapts slower) |
| `ACC_MAX` | 8 m/s² | clamp on the predicted residual |
| `SLEW` | 10 m/s³ | slew limit on the applied feedforward |
| `OPTIONS` | 0 | bit 0: horizontal feedforward only |

Log messages, at 50 Hz while armed and `ENABLE` > 0:

- `NFI`: the features.
- `NFO`: the measured residual, the prediction, the applied feedforward, `throttle_out`, `throttle_hover` and the status.

## Use

```bash
cd drone/firmware/neuralfly
just venv            # uv venv: numpy, torch (CPU), pymavlink, pytest
just test            # cargo test + Rust/Python parity + reference unit tests
just build-ardupilot # clone/patch/build SITL (NFLY_AP_DIR overrides the tree location)
just collect         # training flights, NFLY_ENABLE 2
just train && just export && just build-ardupilot
just tune && just eval && just report
```

Cube Orange (built and linked 2026-12-04; never flashed):

- Run `just build-ardupilot CubeOrange`. Add `CubeOrange-stock` to build the same checkout without the
  library, into `build-stock/`. That build is stock 4.7.1 and gives the size baseline.
- It needs the Rust target `thumbv7em-none-eabihf` and `arm-none-eabi-gcc`. Arm GNU Toolchain 14.2.rel1
  (GCC 14.2.1) works.
- The script builds the crate with `-C target-cpu=cortex-m7`.
- A build machine without Rust uses `NFLY_PREBUILT_LIB=<path to libneuralfly.a>`; cargo is then not run.
  Build that library on another machine:
  `RUSTFLAGS="-C target-cpu=cortex-m7" cargo build --release --lib --target thumbv7em-none-eabihf`.
- `ARM_GCC_DIR=<toolchain root>` puts that toolchain first on PATH. `NFLY_JOBS=<n>` caps `waf -j`.
- The script pre-links the Rust archive with `arm-none-eabi-ld -r`, then makes every symbol except `nf_*`
  local (`objcopy --keep-global-symbol`). The raw archive exports about 1,350 compiler-builtins symbols:
  libm, `memcmp`, `strlen` and `__aeabi_*`. Linked raw, they replace newlib's versions in the whole
  firmware. See RESULTS.md.
- The waf glue (patch 0004) passes the library in `LDFLAGS`, not `STLIB`. GNU ld must see it after the
  vehicle's static libraries, or the `nf_*` references stay undefined.
- The crate needs no `libm` and does not allocate.
