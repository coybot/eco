use super::*;

fn cfg(mode: u32) -> NfConfig {
    NfConfig { lambda: 0.01, q: 0.5, r: 0.05, p0: 1.0, a_max: 0.0, mode }
}

fn x0() -> [f32; DIM_X] {
    [1.0, -0.5, 0.2, 1.0, 0.0, 0.0, 0.0, 0.4, 0.42, 0.38, 0.41]
}

fn new_state(c: &NfConfig) -> NfState {
    let mut s = NfState::zeroed();
    assert_eq!(s.init(c), NF_OK);
    s
}

#[test]
fn state_layout_matches_header() {
    // include/neuralfly.h: 3x3 a, 3x3 P, 6-word config, m, n_updates.
    assert_eq!(DIM_A, 3);
    assert_eq!(nf_state_size(), (9 + 9 + 6 + 2) * 4);
    assert_eq!(core::mem::size_of::<NfConfig>(), 24);
}

#[test]
fn constant_mode_learns_a_constant_residual() {
    let mut s = new_state(&NfConfig { q: 2.0, ..cfg(MODE_CONSTANT) });
    let y = [1.5f32, -0.7, 0.3];
    let mut out = [0.0; 3];
    for _ in 0..500 {
        assert_eq!(s.step(&x0(), Some(&y), 0.02, &mut out), NF_OK);
    }
    for k in 0..3 {
        assert!((out[k] - y[k]).abs() < 0.02, "axis {k}: {} vs {}", out[k], y[k]);
    }
    assert_eq!(s.m, 1);
}

#[test]
fn nf_mode_recovers_coefficients_in_its_basis() {
    let mut s = new_state(&cfg(MODE_NF));
    let a_true = [[0.8f32, -0.2, 0.1], [-0.5, 0.4, 0.0], [0.3, 0.2, -0.4]];
    let mut out = [0.0; 3];
    let mut err = 0.0f32;
    for t in 0..3000 {
        let tt = t as f32 * 0.02;
        let mut x = x0();
        x[0] = 3.0 * (0.7 * tt).sin();
        x[1] = 2.0 * (1.3 * tt).cos();
        x[7] = 0.4 + 0.1 * (0.5 * tt).sin();
        let mut phi = [0.0; DIM_A];
        basis(&x, &mut phi);
        let mut y = [0.0f32; 3];
        for k in 0..3 {
            for i in 0..DIM_A {
                y[k] += phi[i] * a_true[i][k];
            }
        }
        s.step(&x, Some(&y), 0.02, &mut out);
        if t > 2500 {
            for k in 0..3 {
                err = err.max((out[k] - y[k]).abs());
            }
        }
    }
    assert!(err < 0.01, "max late error {err}");
}

#[test]
fn predict_only_does_not_update() {
    let mut s = new_state(&cfg(MODE_CONSTANT));
    let mut out = [0.0; 3];
    s.step(&x0(), Some(&[1.0, 1.0, 1.0]), 0.02, &mut out);
    let a_before = s.a;
    s.step(&x0(), None, 0.02, &mut out);
    assert_eq!(s.n_updates, 1);
    // Only forgetting applies.
    let d = 1.0 - 0.01 * 0.02;
    assert!((s.a[0][0] - a_before[0][0] * d).abs() < 1e-7);
}

#[test]
fn bad_inputs_zero_output_and_keep_state() {
    let mut s = new_state(&cfg(MODE_NF));
    let mut out = [0.0; 3];
    s.step(&x0(), Some(&[0.5, 0.5, 0.5]), 0.02, &mut out);
    let before = s;
    let mut x = x0();
    x[3] = f32::NAN;
    out = [9.0; 3];
    assert_eq!(s.step(&x, Some(&[0.0; 3]), 0.02, &mut out), NF_BAD_INPUT);
    assert_eq!(out, [0.0; 3]);
    assert_eq!(s.step(&x0(), Some(&[f32::INFINITY, 0.0, 0.0]), 0.02, &mut out), NF_BAD_INPUT);
    assert_eq!(s.step(&x0(), None, 0.0, &mut out), NF_BAD_INPUT);
    assert_eq!(s.step(&x0(), None, -0.02, &mut out), NF_BAD_INPUT);
    assert_eq!(s.step(&x0(), None, DT_MAX * 2.0, &mut out), NF_BAD_INPUT);
    assert_eq!(s.a, before.a);
    assert_eq!(s.p, before.p);
}

#[test]
fn clamp_limits_the_norm() {
    let mut s = new_state(&NfConfig { a_max: 0.5, q: 2.0, ..cfg(MODE_CONSTANT) });
    let mut out = [0.0; 3];
    let mut st = NF_OK;
    for _ in 0..500 {
        st = s.step(&x0(), Some(&[3.0, 4.0, 0.0]), 0.02, &mut out);
    }
    assert_eq!(st, NF_CLAMPED);
    let n = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
    assert!((n - 0.5).abs() < 1e-5, "norm {n}");
    assert!((out[0] / out[1] - 0.75).abs() < 1e-4);
}

#[test]
fn divergence_resets() {
    let mut s = new_state(&NfConfig { r: 1e-30, ..cfg(MODE_CONSTANT) });
    let mut out = [0.0; 3];
    // Finite but huge: the update overflows to inf.
    let st = s.step(&x0(), Some(&[3e38, 3e38, 3e38]), 0.02, &mut out);
    let st2 = s.step(&x0(), Some(&[-3e38, 3e38, -3e38]), 0.02, &mut out);
    assert!(st == NF_DIVERGED || st2 == NF_DIVERGED);
    assert_eq!(out, [0.0; 3]);
    assert_eq!(s.n_updates, 0);
    assert_eq!(s.a, [[0.0; 3]; DIM_A]);
}

#[test]
fn invalid_config_is_rejected() {
    let mut s = NfState::zeroed();
    assert_eq!(s.init(&NfConfig { r: 0.0, ..cfg(MODE_NF) }), NF_BAD_INPUT);
    assert_eq!(s.init(&NfConfig { mode: 7, ..cfg(MODE_NF) }), NF_BAD_INPUT);
    assert_eq!(s.init(&NfConfig { q: f32::NAN, ..cfg(MODE_NF) }), NF_BAD_INPUT);
    unsafe {
        assert_eq!(nf_init(core::ptr::null_mut(), &cfg(MODE_NF)), NF_BAD_INPUT);
        assert_eq!(nf_step(&mut s, core::ptr::null(), core::ptr::null(), 0.02, [0.0f32; 3].as_mut_ptr()), NF_BAD_INPUT);
    }
}

#[test]
fn sqrt_is_accurate() {
    for &v in &[1e-6f32, 0.25, 1.0, 2.0, 123.456, 1e6] {
        assert!((sqrtf(v) - v.sqrt()).abs() <= 2e-7 * v.sqrt(), "{v}");
    }
    assert_eq!(sqrtf(0.0), 0.0);
    assert_eq!(sqrtf(-1.0), 0.0);
}

/// Step-by-step parity with the Python reference (python/make_golden.py).
#[test]
fn matches_python_reference_golden() {
    let bytes: &[u8] = include_bytes!("../testdata/golden.nfg");
    assert_eq!(&bytes[..4], b"NFG1");
    let rd_u32 = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
    let rd_f32 = |o: usize| f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
    let n_cases = rd_u32(4) as usize;
    let mut off = 8;
    let mut worst = 0.0f32;
    for _ in 0..n_cases {
        let c = NfConfig {
            mode: rd_u32(off),
            lambda: rd_f32(off + 4),
            q: rd_f32(off + 8),
            r: rd_f32(off + 12),
            p0: rd_f32(off + 16),
            a_max: rd_f32(off + 20),
        };
        let n = rd_u32(off + 24) as usize;
        off += 28;
        let mut s = new_state(&c);
        // Scale for the relative error: the largest |expected output| in this case.
        let rec = 4 * (11 + 3 + 1 + 3 + 1);
        let mut scale = 1e-6f32;
        for t in 0..n {
            for k in 0..3 {
                scale = scale.max(rd_f32(off + t * rec + 4 * (15 + k)).abs());
            }
        }
        for _ in 0..n {
            let mut x = [0.0f32; DIM_X];
            for i in 0..DIM_X {
                x[i] = rd_f32(off + 4 * i);
            }
            let y = [rd_f32(off + 44), rd_f32(off + 48), rd_f32(off + 52)];
            let dt = rd_f32(off + 56);
            let exp = [rd_f32(off + 60), rd_f32(off + 64), rd_f32(off + 68)];
            let exp_st = i32::from_le_bytes(bytes[off + 72..off + 76].try_into().unwrap());
            off += rec;
            let mut out = [0.0f32; 3];
            let st = s.step(&x, Some(&y), dt, &mut out);
            assert_eq!(st, exp_st);
            for k in 0..3 {
                let rel = (out[k] - exp[k]).abs() / scale;
                worst = worst.max(rel);
            }
        }
    }
    assert!(worst <= 1e-5, "worst relative error {worst}");
}

/// Host timing of one NF step (basis + update). `cargo test --release -- --ignored --nocapture`
#[test]
#[ignore]
fn bench_step() {
    let mut s = new_state(&cfg(MODE_NF));
    let mut out = [0.0f32; 3];
    let n = 200_000;
    let t0 = std::time::Instant::now();
    for i in 0..n {
        let mut x = x0();
        x[0] = (i % 100) as f32 * 0.01;
        s.step(core::hint::black_box(&x), Some(&[0.1, 0.2, 0.3]), 0.02, &mut out);
    }
    let ns = t0.elapsed().as_nanos() as f64 / n as f64;
    println!("nf_step: {ns:.0} ns per step on the host");
}
