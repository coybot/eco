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

## Results (2026-12-04, all runs on the development Mac, SITL speedup 10)

### Pass bars

| Bar | Measured | Result |
|---|---|---|
| NF ≤ 0.8 × stock at 8 m/s | 0.130 / 0.495 m = **0.26** | **PASS** |
| NF ≤ 0.8 × stock at 12 m/s (outside the training winds) | 0.256 / 0.736 m = **0.35** | **PASS** |
| NF ≤ 1.05 × stock at 0 m/s | 0.084 / 0.299 m = **0.28** | **PASS** |
| `cargo test` | 10/10 pass | **PASS** |
| Rust vs Python reference, ≤ 1e-5 relative | worst 1.8e-7 over 24 recorded evaluation flights × 2 modes, plus a synthetic sequence | **PASS** |
| Build for `thumbv7em-none-eabihf` | rustc 1.97.0 staticlib builds; CubeOrange `arducopter.apj`/`.bin` build and link with GCC 14.2.1 | **PASS** (build only; never flashed) |

### Tracking error, figure-8, mean over 3 seeds (± std)

Mean horizontal error is in m. The ratio is to stock at the same wind. The 3D error is within 0.003 m of the
horizontal error in every cell: the vertical error is about 1 cm.

| Wind (m/s) | Stock | NF | NF-Constant | NF / stock | NF-Const / stock |
|---|---|---|---|---|---|
| 0 | 0.299 ± 0.005 | **0.084 ± 0.003** | 0.086 ± 0.002 | 0.28 | 0.29 |
| 4 | 0.378 ± 0.009 | **0.106 ± 0.003** | 0.107 ± 0.004 | 0.28 | 0.28 |
| 8 | 0.495 ± 0.027 | 0.130 ± 0.006 | **0.126 ± 0.005** | 0.26 | 0.26 |
| 12 | 0.736 ± 0.093 | **0.256 ± 0.095** | 0.258 ± 0.093 | 0.35 | 0.35 |

Per seed, at 12 m/s:

| Arm | Seed 0 | Seed 1 | Seed 2 |
|---|---|---|---|
| Stock | 0.796 | 0.806 | 0.604 |
| NF | 0.249 | 0.375 | 0.144 |
| NF-Constant | 0.250 | 0.376 | 0.149 |

- Even the worst single seed (seed 1) is at 0.47 × stock.
- Mean 3D error:
  - stock 0.299 / 0.378 / 0.495 / 0.737 m;
  - NF 0.084 / 0.106 / 0.131 / 0.257 m;
  - NF-Constant 0.086 / 0.107 / 0.127 / 0.260 m.
- Raw values are in `runs/eval/summary.json`. It is not committed; regenerate it with `just eval && just report`.

### NF vs NF-Constant

**At the tuned gain (q = 5) they are equal.** The differences are within one standard deviation at every wind.

The reason is the adaptation rate:

- The tuned observer is fast: steady-state bandwidth √(q/r) ≈ 30 rad/s.
- At that rate the adapted constant follows the residual almost as soon as it changes.
- The learned basis then has little left to explain.

This matches T7's minimal sim, where NF-Constant matched or beat NF.

**When adaptation is slow, the basis does carry information.** Secondary arms, not part of the pass bar, ran
the same matrix at q = 0.05 for both modes:

| Wind (m/s) | NF, q 0.05 | NF-Constant, q 0.05 | NF / NF-Const |
|---|---|---|---|
| 0 | 0.096 | 0.119 | 0.81 |
| 4 | 0.125 | 0.150 | 0.83 |
| 8 | 0.150 | 0.179 | 0.84 |
| 12 | 0.272 | 0.303 | 0.90 |

Both slow arms are worse than the fast ones.

Offline, the learned basis also predicts the next residual better:

- Training validation, one-step MSE on the 6 held-out flights at the deployed gain: NF 0.38 vs
  NF-Constant 0.44 (m/s²)². Without learning (prediction 0) it is 10.7.
- On-board, the one-step MSE is 0.098 / 0.133 / 0.293 / 1.65 for NF and 0.105 / 0.144 / 0.306 / 1.67 for
  NF-Constant, at 0 / 4 / 8 / 12 m/s.

So NF's better prediction exists but does not turn into better tracking once the observer is fast. A real
aircraft is different on two counts:

- Real accelerometers are noisier.
- Vibration may force a lower q.

At a lower q, the slow-gain result above suggests the basis would be worth having.

### Integration checks

- **The on-board prediction is the crate.** The `NFO.P*` values ArduPilot logged in flight equal a host replay
  of the Rust library on the logged `NFI`/`NFO` inputs. The match is bit-exact (relative error 0) in all 24 NF and
  NF-Constant evaluation flights (`just parity`).
- **`NFLY_ENABLE 0` flies like unpatched ArduPilot.**
  - The same stock conditions were flown with a binary built *without* the library (`just stockcheck`;
    `AP_NEURALFLY_ENABLED` 0).
  - At 0 m/s, seeds 0-2: 0.293 / 0.299 / 0.307 m. The patched build gave 0.293 / 0.298 / 0.306 m.
  - At 8 m/s: 0.523 / 0.459 / 0.504 m. The patched build gave 0.523 / 0.458 / 0.503 m.
  - The remaining ≤ 1 mm comes from MAVLink command timing. SITL is not deterministic through the Python link.
- **Bit-for-bit is by construction.** With `NFLY_ENABLE 0`:
  - `AC_NeuralFly::update()` returns before computing anything;
  - the position controller's feedforward flag stays false, so its arithmetic is unchanged.
  - A build without `NFLY_RUST_LIB` compiles all of it out.
  - This was not checked by a deterministic replay.
- **The clamp is active at 12 m/s.** At 12 m/s, NFLY_ACC_MAX = 8 m/s² clamped 25-34 % of the steps. The mean
  |horizontal feedforward| was 6.3 m/s². The 12 m/s result is therefore partly limited by the clamp and by the
  45° lean limit. ACC_MAX was not changed after seeing this, so that the evaluation stays unbiased.

### Tuning (training wind 6 m/s, random path, 2 seeds; mean horizontal error, m)

| q | 0.01 | 0.05 | 0.2 | 1 | 5 | 20 | 100 |
|---|---|---|---|---|---|---|---|
| NF | 0.168 | 0.157 | 0.151 | 0.148 | 0.146 | 0.146 | 0.145 |
| NF-Constant | 0.217 | 0.178 | 0.163 | 0.151 | 0.147 | 0.146 | 0.145 |

- Stock was 0.283 m.
- The first grid (0.01-1) put both optima at its edge, so it was extended to 100.
- Selection rule, written down after seeing the extended grid: take the smallest q within 2 % of the best. That
  gives q = 5 for both modes. R = 0.005, λ = 0.01 and ACC_MAX = 8 were not tuned.

### Training data and basis

- **Flights.** 24 SITL flights in log-only mode (`NFLY_ENABLE 2`, stock control), 58 min of 50 Hz data in total.
  - Winds 0, 2, 4, 6, 8 and 10 m/s.
  - Directions are random.
  - Turbulence 0.5, 1.0 or 1.5 m/s.
  - Per wind: 2 figure-8s (random size 8-14 m, period 18-30 s, orientation) and 2 random-waypoint flights
    (150 s each).
- **Split.** Each flight is one DAIML condition. 18 flights for training (108,729 samples), 6 held out (one
  random-waypoint flight per wind).
- **DAIML.** Written from the paper:
  - basis 11-50-60-50-2 ReLU plus a constant;
  - least-squares adaptation on K = 64 samples, loss on B = 256;
  - spectral norm ≤ 2, Adam 5e-4, 1500 epochs, 3 seeds.
  - **The adversarial term was not implemented** (α = 0). T7 found it inert on the authors' data.
- **Selection.** Seed 0 had the best validation score (0.3825 vs 0.4024 and 0.3918).
- **Size.** 6,812 parameters, about 27 kB as f32. `weights.rs` is 121 kB of source.
- **Compute.** About 6.7 k MAC per step.
  - Host (Apple silicon): 1.0 µs per `nf_step` (`cargo test --release -- --ignored`).
  - Cortex-M7 at 480 MHz: projected, not measured, at about 15-30 µs per step. At 50 Hz that is under 0.2 % of
    the CPU.

### Cube Orange build (2026-12-04)

ArduCopter 4.7.1 (dbe79216), board `CubeOrange`, Arm GNU Toolchain 14.2.rel1 (GCC 14.2.1), `waf -j8`.
The Rust library was built on the Mac (`thumbv7em-none-eabihf`, `-C target-cpu=cortex-m7`, release, LTO) and
passed to the build machine with `NFLY_PREBUILT_LIB`. Rust is not installed on that machine. The stock build
is the same checkout configured without the library, so `AP_NEURALFLY_ENABLED` is 0.

| | Stock 4.7.1 | Neural-Fly | Delta |
|---|---|---|---|
| Flash used (text + data), B | 1,629,700 | 1,663,896 | +34,196 (+2.1 %) |
| Flash free, B | 336,380 | 302,180 | |
| `.data`, B | 4,620 | 4,620 | 0 |
| `.bss` (static RAM), B | 136,624 | 136,852 | +228 |
| `arducopter.apj`, B | 1,475,681 | 1,515,505 | |

- Rust crate sections in the final image: about 4.7 kB `.text`, 27.2 kB `.rodata` (the weights), no
  `.data` or `.bss`. `NfState` (104 B) lives inside `AC_NeuralFly` in the `copter` object.
- The +228 B of `.bss` is the `AC_NeuralFly` member of `copter`.
- The C++ side (`AC_NeuralFly`, the Copter task and the `AC_PosControl` hook) adds about 2.1 kB of code.
- Both builds print the same linker warning: a LOAD segment with RWX permissions. It is stock behaviour.
- `NFLY_ENABLE` defaults to 0: `AP_GROUPINFO("ENABLE", 1, AC_NeuralFly, _enable, 0)` in patch 0001.

**Two link problems, both fixed:**

1. **Link order.** waf put `-lneuralfly` (from `STLIB`) before `-lArduCopter_libs`. GNU ld then left every
   `nf_*` reference undefined. Patch 0004 now appends the library to `LDFLAGS`, which come last. The Mac SITL
   linker does not care about the order, so SITL never showed this.
2. **compiler-builtins displaced newlib.** The first Cube link succeeded at +49,004 B. A symbol diff against
   stock showed newlib's `sinf`, `cosf`, `powf`, `fmod`, `__kernel_rem_pio2` and `__aeabi_dmul` gone
   (-17.8 kB). Rust's compiler-builtins versions had replaced them (+30.9 kB). The raw `libneuralfly.a`
   exports about 1,350 global symbols, and it comes before newlib on the link line. That firmware would have
   run Rust's libm everywhere, even with `NFLY_ENABLE 0`. `build_ardupilot.sh` now pre-links the archive and
   keeps only `nf_*` global. After the fix, the symbol diff against stock shows only Neural-Fly code, plus
   one local `__aeabi_memclr4` (174 B) used by the Rust code.

### SITL re-check after the final patches (2026-12-04)

Patch 0004 and `build_ardupilot.sh` changed after the SITL campaign. I re-applied 0001-0004 (plus the
mac-build-only patch) to a clean checkout at dbe79216 with the script and rebuilt SITL.

- The patched source tree is identical to the one the campaign used (`git diff` is empty). A second build
  into a fresh output directory gives a bit-identical binary. The binary hash still differs from the
  campaign's, because the rebased commits change the embedded git hash.
- **No symbol shadowing in SITL.** Against the stock SITL build, the patched binary has 17 new defined
  symbols, all Neural-Fly (`AC_NeuralFly`, `update_neuralfly`, `nf_*`, the Rust `basis`/`step`/`dot`). No
  stock symbol is missing, and the dylib-imported symbol lists (`sinf`, `powf`, `memcpy`, ...) are identical.
  The host Rust archive (aarch64-apple-darwin) exports compiler-rt helpers, but no libm or mem functions, and
  none of them are linked. The symbol hiding is therefore applied to the Cube path only. The earlier SITL
  numbers were not affected.
- **8 m/s, seed 1, re-flown** with the rebuilt binary (mean horizontal error, m):

  | Arm | Campaign | Re-fly |
  |---|---|---|
  | Stock | 0.458 | 0.457 |
  | NF | 0.129 | 0.129 |
  | NF-Constant | 0.122 | 0.121 |

  All three agree within 1.3 mm. SITL with streamed MAVLink targets is not bit-reproducible: the send lag
  differs from run to run (NF-Constant had one 190 ms send stall in the re-fly). That is the size of the
  difference.

### Not done or not verified

- **The Cube Orange firmware was built, not flashed or run.** No on-target timing, no HIL, no flight.
- **No real-aircraft data.** The basis has learned only SITL's drag model, and real flight logs are needed. The
  gains were tuned on a noise-free-ish simulated IMU.
- **The paper's tracking-error term is not implemented.** Neither is the adversarial term.
- **ACC_MAX and the 45° lean limit bind at 12 m/s.** The effect of raising either was not explored.
- **The tracking metric uses the EKF position.** That is what the controller sees. In SITL with GPS it is close
  to the truth, but the error against the truth was not separately measured.
