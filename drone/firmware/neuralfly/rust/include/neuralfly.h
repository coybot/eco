/*
 * C ABI of the neuralfly Rust crate (src/lib.rs). Keep in sync by hand; the C++ wrapper
 * checks sizeof(nf_state_t) against nf_state_size() at start-up.
 *
 * Units: features x[11] = NED velocity (m/s, 3), attitude quaternion body->NED (w,x,y,z),
 * motor thrust outputs (thrust-linearised, 0..1, 4). Residual y[3] and prediction out[3]:
 * acceleration, NED, m/s^2.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NF_DIM_X 11
#define NF_DIM_Y 3
#define NF_DIM_A 3

#define NF_MODE_NF 0u
#define NF_MODE_CONSTANT 1u

#define NF_OK 0
#define NF_CLAMPED 1
#define NF_BAD_INPUT (-1)
#define NF_DIVERGED (-2)

typedef struct {
    float lambda;  /* forgetting rate, 1/s */
    float q;       /* process noise Q, per second */
    float r;       /* measurement noise R, (m/s^2)^2 s */
    float p0;      /* initial covariance diagonal */
    float a_max;   /* clamp on |prediction|, m/s^2; <= 0 disables */
    uint32_t mode; /* NF_MODE_NF or NF_MODE_CONSTANT */
} nf_config_t;

typedef struct {
    float a[NF_DIM_A][NF_DIM_Y];
    float p[NF_DIM_A][NF_DIM_A];
    nf_config_t cfg;
    uint32_t m;
    uint32_t n_updates;
} nf_state_t;

uint32_t nf_state_size(void);
uint32_t nf_weights_id(void);
int32_t nf_init(nf_state_t *state, const nf_config_t *cfg);
void nf_reset(nf_state_t *state);
/* y may be NULL: predict without a measurement update. out is zeroed on error returns. */
int32_t nf_step(nf_state_t *state, const float *x, const float *y, float dt, float *out);
int32_t nf_basis(const float *x, float *phi);

#ifdef __cplusplus
}
#endif
