//! Neural-Fly-style online wind adaptation, written from the paper:
//! O'Connell et al., "Neural-Fly enables rapid learning for agile flight in strong winds",
//! Science Robotics 7(66), eabm6597, 2022.
//!
//! The residual acceleration (m/s², NED) is modelled as `y ≈ phi(x)ᵀ a`, where
//! * `phi(x)` is a fixed basis: a small MLP trained offline with DAIML, plus a constant
//!   element (so the learned model contains the NF-Constant model), and
//! * `a` (DIM_A x 3) is adapted online with the Kalman/RLS form of the paper's composite
//!   adaptation law, prediction-error term only:
//!     a'  = -lambda a - P phi R⁻¹ (phiᵀ a - y)
//!     P'  = -2 lambda P + Q - P phi R⁻¹ phiᵀ P
//!   discretised as a Kalman filter with process noise `q·dt` and measurement noise
//!   `r/dt`, so the gains do not depend on the call rate. One covariance `P` is shared by
//!   the three output axes.
//! NF-Constant (mode 1) uses `phi = [1]`: an adaptive disturbance observer.
//!
//! The paper's tracking-error term (`+ P phi s`) is not implemented: ArduPilot's own
//! velocity-loop integrator already plays that role.
//!
//! `no_std`, f32 only, no allocation, no panics on any input. C ABI in `include/neuralfly.h`.
#![cfg_attr(not(test), no_std)]

mod weights;

/// Input features: NED velocity (3, m/s), attitude quaternion body->NED (4, w x y z),
/// motor thrust outputs (4, thrust-linearised, 0..1).
pub const DIM_X: usize = 11;
/// Output: residual acceleration, NED, m/s².
pub const DIM_Y: usize = 3;
/// Basis size: learned features + 1 constant.
pub const DIM_A: usize = weights::DIM_PHI + 1;

pub const MODE_NF: u32 = 0;
pub const MODE_CONSTANT: u32 = 1;

pub const NF_OK: i32 = 0;
/// Output was clamped to `a_max`.
pub const NF_CLAMPED: i32 = 1;
/// Bad argument (null pointer, non-finite input, dt out of range). Output zeroed, state unchanged.
pub const NF_BAD_INPUT: i32 = -1;
/// The update produced a non-finite state. State reset, output zeroed.
pub const NF_DIVERGED: i32 = -2;

/// Largest accepted step, s. Longer gaps should call `nf_reset`.
pub const DT_MAX: f32 = 0.5;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NfConfig {
    /// Forgetting rate lambda, 1/s (paper: 0.01).
    pub lambda: f32,
    /// Process noise Q (continuous, per second) on each element of a.
    pub q: f32,
    /// Measurement noise R (continuous, (m/s²)²·s).
    pub r: f32,
    /// Initial / reset covariance diagonal.
    pub p0: f32,
    /// Clamp on the norm of the predicted residual, m/s². <= 0 disables the clamp.
    pub a_max: f32,
    /// MODE_NF or MODE_CONSTANT.
    pub mode: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct NfState {
    /// Adapted coefficients, a[i][axis]. Only the first `m` rows are used.
    pub a: [[f32; DIM_Y]; DIM_A],
    /// Shared covariance, m x m in the top-left corner.
    pub p: [[f32; DIM_A]; DIM_A],
    pub cfg: NfConfig,
    /// Active basis size (DIM_A for NF, 1 for NF-Constant).
    pub m: u32,
    /// Number of measurement updates since the last reset (saturates).
    pub n_updates: u32,
}

impl NfState {
    pub const fn zeroed() -> Self {
        NfState {
            a: [[0.0; DIM_Y]; DIM_A],
            p: [[0.0; DIM_A]; DIM_A],
            cfg: NfConfig { lambda: 0.0, q: 0.0, r: 1.0, p0: 1.0, a_max: 0.0, mode: MODE_NF },
            m: DIM_A as u32,
            n_updates: 0,
        }
    }

    pub fn init(&mut self, cfg: &NfConfig) -> i32 {
        if !cfg_valid(cfg) {
            return NF_BAD_INPUT;
        }
        self.cfg = *cfg;
        self.m = if cfg.mode == MODE_CONSTANT { 1 } else { DIM_A as u32 };
        self.reset();
        NF_OK
    }

    pub fn reset(&mut self) {
        self.a = [[0.0; DIM_Y]; DIM_A];
        self.p = [[0.0; DIM_A]; DIM_A];
        let m = self.m as usize;
        for i in 0..m.min(DIM_A) {
            self.p[i][i] = self.cfg.p0;
        }
        self.n_updates = 0;
    }

    fn features(&self, x: &[f32; DIM_X], phi: &mut [f32; DIM_A]) {
        if self.cfg.mode == MODE_CONSTANT {
            *phi = [0.0; DIM_A];
            phi[0] = 1.0;
        } else {
            basis(x, phi);
        }
    }

    /// One adaptation + prediction step. `y = None` predicts without a measurement update.
    pub fn step(&mut self, x: &[f32; DIM_X], y: Option<&[f32; DIM_Y]>, dt: f32, out: &mut [f32; DIM_Y]) -> i32 {
        *out = [0.0; DIM_Y];
        if !(dt > 0.0 && dt <= DT_MAX) || !all_finite(x) || !y.map_or(true, |v| all_finite(v)) {
            return NF_BAD_INPUT;
        }
        let m = (self.m as usize).min(DIM_A);
        let mut phi = [0.0f32; DIM_A];
        self.features(x, &mut phi);

        // Time update: forgetting and process noise.
        let mut d = 1.0 - self.cfg.lambda * dt;
        if d < 0.0 {
            d = 0.0;
        }
        let qd = self.cfg.q * dt;
        for i in 0..m {
            for k in 0..DIM_Y {
                self.a[i][k] *= d;
            }
            for j in 0..m {
                self.p[i][j] *= d * d;
            }
            self.p[i][i] += qd;
        }

        // Measurement update (Kalman / RLS with shared covariance).
        if let Some(y) = y {
            let mut pphi = [0.0f32; DIM_A];
            for i in 0..m {
                let mut acc = 0.0f32;
                for j in 0..m {
                    acc += self.p[i][j] * phi[j];
                }
                pphi[i] = acc;
            }
            let mut s = self.cfg.r / dt;
            for i in 0..m {
                s += phi[i] * pphi[i];
            }
            let mut e = [0.0f32; DIM_Y];
            for k in 0..DIM_Y {
                let mut pred = 0.0f32;
                for i in 0..m {
                    pred += phi[i] * self.a[i][k];
                }
                e[k] = y[k] - pred;
            }
            for i in 0..m {
                let gain = pphi[i] / s;
                for k in 0..DIM_Y {
                    self.a[i][k] += gain * e[k];
                }
            }
            for i in 0..m {
                for j in 0..m {
                    self.p[i][j] -= pphi[i] * pphi[j] / s;
                }
            }
            // Keep P symmetric in f32.
            for i in 0..m {
                for j in (i + 1)..m {
                    let v = 0.5 * (self.p[i][j] + self.p[j][i]);
                    self.p[i][j] = v;
                    self.p[j][i] = v;
                }
            }
            self.n_updates = self.n_updates.saturating_add(1);
        }

        // Divergence guard.
        let mut ok = true;
        for i in 0..m {
            ok &= all_finite(&self.a[i]);
            ok &= all_finite(&self.p[i]);
            ok &= self.p[i][i] > 0.0;
        }
        if !ok {
            self.reset();
            return NF_DIVERGED;
        }

        // Prediction with the updated coefficients.
        for k in 0..DIM_Y {
            let mut acc = 0.0f32;
            for i in 0..m {
                acc += phi[i] * self.a[i][k];
            }
            out[k] = acc;
        }
        if self.cfg.a_max > 0.0 {
            let n2 = out[0] * out[0] + out[1] * out[1] + out[2] * out[2];
            let amax2 = self.cfg.a_max * self.cfg.a_max;
            if n2 > amax2 {
                let scale = self.cfg.a_max / sqrtf(n2);
                for v in out.iter_mut() {
                    *v *= scale;
                }
                return NF_CLAMPED;
            }
        }
        NF_OK
    }
}

fn cfg_valid(c: &NfConfig) -> bool {
    let fin = c.lambda.is_finite() && c.q.is_finite() && c.r.is_finite() && c.p0.is_finite() && c.a_max.is_finite();
    fin && c.lambda >= 0.0 && c.q >= 0.0 && c.r > 0.0 && c.p0 > 0.0 && (c.mode == MODE_NF || c.mode == MODE_CONSTANT)
}

fn all_finite(v: &[f32]) -> bool {
    v.iter().all(|x| x.is_finite())
}

/// sqrt without libm: Newton iterations from a bit-level guess. Only used for the clamp.
fn sqrtf(x: f32) -> f32 {
    if !(x > 0.0) {
        return 0.0;
    }
    let mut g = f32::from_bits((x.to_bits() >> 1) + 0x1fbd_1df5);
    for _ in 0..4 {
        g = 0.5 * (g + x / g);
    }
    g
}

/// The learned basis: ReLU MLP, then a constant 1 appended.
/// Input normalisation is folded into the first layer by the export script.
pub fn basis(x: &[f32; DIM_X], phi: &mut [f32; DIM_A]) {
    let mut h1 = [0.0f32; weights::H1];
    dense_relu(&weights::W1, &weights::B1, x, &mut h1);
    let mut h2 = [0.0f32; weights::H2];
    dense_relu(&weights::W2, &weights::B2, &h1, &mut h2);
    let mut h3 = [0.0f32; weights::H3];
    dense_relu(&weights::W3, &weights::B3, &h2, &mut h3);
    for (o, (row, b)) in weights::W4.iter().zip(weights::B4.iter()).enumerate() {
        phi[o] = dot(row, &h3) + b;
    }
    phi[DIM_A - 1] = 1.0;
}

fn dot<const N: usize>(w: &[f32; N], x: &[f32; N]) -> f32 {
    let mut acc = 0.0f32;
    for j in 0..N {
        acc += w[j] * x[j];
    }
    acc
}

fn dense_relu<const I: usize, const O: usize>(w: &[[f32; I]; O], b: &[f32; O], x: &[f32; I], out: &mut [f32; O]) {
    for o in 0..O {
        let v = dot(&w[o], x) + b[o];
        out[o] = if v > 0.0 { v } else { 0.0 };
    }
}

// ---------------------------------------------------------------- C ABI

/// Size of `NfState` in bytes, so C/C++ can check its mirror struct.
#[no_mangle]
pub extern "C" fn nf_state_size() -> u32 {
    core::mem::size_of::<NfState>() as u32
}

/// Identifier of the compiled-in basis weights (CRC32 of the exported tensors).
#[no_mangle]
pub extern "C" fn nf_weights_id() -> u32 {
    weights::WEIGHTS_ID
}

/// Initialise `state` with `cfg`. Returns NF_OK or NF_BAD_INPUT.
///
/// # Safety
/// `state` and `cfg` must be valid pointers (null is checked).
#[no_mangle]
pub unsafe extern "C" fn nf_init(state: *mut NfState, cfg: *const NfConfig) -> i32 {
    if state.is_null() || cfg.is_null() {
        return NF_BAD_INPUT;
    }
    let s = &mut *state;
    *s = NfState::zeroed();
    s.init(&*cfg)
}

/// Reset the adapted coefficients and covariance, keeping the configuration.
///
/// # Safety
/// `state` must be a valid pointer to an initialised state (null is checked).
#[no_mangle]
pub unsafe extern "C" fn nf_reset(state: *mut NfState) {
    if let Some(s) = state.as_mut() {
        s.reset();
    }
}

/// One step: `x[11]` features, `y[3]` measured residual acceleration (NED, m/s²) or null for
/// predict-only, `dt` seconds since the previous step. Writes the predicted residual
/// acceleration (NED, m/s²) to `out[3]`; it is zero on any error return.
///
/// # Safety
/// Pointers must be valid for the stated lengths (nulls are checked; `y` may be null).
#[no_mangle]
pub unsafe extern "C" fn nf_step(state: *mut NfState, x: *const f32, y: *const f32, dt: f32, out: *mut f32) -> i32 {
    if state.is_null() || x.is_null() || out.is_null() {
        return NF_BAD_INPUT;
    }
    let s = &mut *state;
    let x = &*(x as *const [f32; DIM_X]);
    let y = if y.is_null() { None } else { Some(&*(y as *const [f32; DIM_Y])) };
    let out = &mut *(out as *mut [f32; DIM_Y]);
    s.step(x, y, dt, out)
}

/// Evaluate the basis (including the constant element) for debugging and tests.
///
/// # Safety
/// `x` must hold 11 floats and `phi` DIM_A floats (nulls are checked).
#[no_mangle]
pub unsafe extern "C" fn nf_basis(x: *const f32, phi: *mut f32) -> i32 {
    if x.is_null() || phi.is_null() {
        return NF_BAD_INPUT;
    }
    basis(&*(x as *const [f32; DIM_X]), &mut *(phi as *mut [f32; DIM_A]));
    NF_OK
}

#[cfg(not(test))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // No code path panics by design; if one ever does, stop here rather than unwind.
    loop {}
}

#[cfg(test)]
mod tests;
