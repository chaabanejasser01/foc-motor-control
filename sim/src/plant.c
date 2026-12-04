#include "sim/plant.h"

#include <math.h>

#include "foc/foc_math.h"

#define COULOMB_SMOOTHING 0.01f /* [rad/s] tanh width of the friction model */
#define TWO_PI_D 6.283185307179586

static float rng_uniform(plant_t *p)
{
    /* xorshift32: deterministic, so every run and test is reproducible */
    uint32_t x = p->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    p->rng = x;
    return ((float)(x >> 8) + 0.5f) * (1.0f / 16777216.0f);
}

static float rng_gauss(plant_t *p)
{
    const float u1 = rng_uniform(p);
    const float u2 = rng_uniform(p);
    return sqrtf(-2.0f * logf(u1)) * cosf(FOC_2PI * u2);
}

void plant_init(plant_t *p, const motor_params_t *m, const sensor_params_t *s, float theta0,
                uint32_t seed)
{
    p->m = *m;
    p->s = *s;
    p->id = p->iq = 0.0f;
    p->omega = 0.0f;
    p->theta = (double)theta0;
    p->te = 0.0f;
    p->locked = false;
    p->rng = seed ? seed : 0x12345678u;
}

float plant_theta_e(const plant_t *p)
{
    return foc_wrap_2pi((float)fmod((double)p->m.pole_pairs * p->theta, TWO_PI_D));
}

/* Integration state. th is the rotation since the start of the PWM period,
 * so it stays small; the absolute angle enters through base_t. */
typedef struct {
    float id, iq, w, th;
} state_t;

typedef struct {
    float th_e0; /* electrical angle at the start of the period, wrapped */
    float cog0;  /* cogging phase at the start of the period, wrapped */
} base_t;

static state_t deriv(const plant_t *p, const base_t *b, state_t x, float va, float vb, float t_load,
                     bool energised)
{
    const motor_params_t *m = &p->m;
    state_t dx = {0.0f, 0.0f, 0.0f, 0.0f};
    const float th_e = b->th_e0 + (float)m->pole_pairs * x.th;
    const float s = sinf(th_e);
    const float c = cosf(th_e);
    const float we = (float)m->pole_pairs * x.w;

    float te = 0.0f;
    if (energised) {
        const float vd = va * c + vb * s;
        const float vq = -va * s + vb * c;
        dx.id = (vd - m->rs * x.id + we * m->lq * x.iq) / m->ld;
        dx.iq = (vq - m->rs * x.iq - we * m->ld * x.id - we * m->flux) / m->lq;
        te = 1.5f * (float)m->pole_pairs * (m->flux * x.iq + (m->ld - m->lq) * x.id * x.iq);
    }

    if (!p->locked) {
        const float t_fric = m->b * x.w + m->tc * tanhf(x.w / COULOMB_SMOOTHING);
        const float t_cog = m->cog_amp * sinf(b->cog0 + (float)m->cog_periods * x.th);
        dx.w = (te - t_fric - t_cog - t_load) / m->j;
        dx.th = x.w;
    }
    return dx;
}

static state_t axpy(state_t x, state_t d, float h)
{
    state_t r = {x.id + h * d.id, x.iq + h * d.iq, x.w + h * d.w, x.th + h * d.th};
    return r;
}

void plant_step(plant_t *p, const foc_outputs_t *u, float t_load, float dt, int substeps)
{
    /* Averaged inverter: pole voltages -> stationary-frame voltages. The
     * common-mode component cancels in the Clarke transform. */
    float va = 0.0f;
    float vb = 0.0f;
    const bool on = u->enable;
    if (on) {
        const float v0 = u->duty[0] * p->s.vbus;
        const float v1 = u->duty[1] * p->s.vbus;
        const float v2 = u->duty[2] * p->s.vbus;
        va = (2.0f * v0 - v1 - v2) * (1.0f / 3.0f);
        vb = (v1 - v2) * FOC_INV_SQRT3;
    } else {
        p->id = p->iq = 0.0f;
    }

    const double th0 = p->theta;
    base_t b;
    b.th_e0 = (float)fmod((double)p->m.pole_pairs * th0, TWO_PI_D);
    b.cog0 = (float)fmod((double)p->m.cog_periods * th0, TWO_PI_D);

    const float h = dt / (float)substeps;
    state_t x = {p->id, p->iq, p->omega, 0.0f};
    for (int k = 0; k < substeps; ++k) {
        const state_t k1 = deriv(p, &b, x, va, vb, t_load, on);
        const state_t k2 = deriv(p, &b, axpy(x, k1, 0.5f * h), va, vb, t_load, on);
        const state_t k3 = deriv(p, &b, axpy(x, k2, 0.5f * h), va, vb, t_load, on);
        const state_t k4 = deriv(p, &b, axpy(x, k3, h), va, vb, t_load, on);
        x.id += h / 6.0f * (k1.id + 2.0f * k2.id + 2.0f * k3.id + k4.id);
        x.iq += h / 6.0f * (k1.iq + 2.0f * k2.iq + 2.0f * k3.iq + k4.iq);
        x.w += h / 6.0f * (k1.w + 2.0f * k2.w + 2.0f * k3.w + k4.w);
        x.th += h / 6.0f * (k1.th + 2.0f * k2.th + 2.0f * k3.th + k4.th);
    }
    p->id = x.id;
    p->iq = x.iq;
    p->omega = p->locked ? 0.0f : x.w;
    p->theta = th0 + (double)x.th;
    p->te = on ? 1.5f * (float)p->m.pole_pairs *
                     (p->m.flux * p->iq + (p->m.ld - p->m.lq) * p->id * p->iq)
               : 0.0f;
}

void plant_phase_currents(const plant_t *p, float i_abc[3])
{
    const float th_e = plant_theta_e(p);
    const foc_dq_t idq = {p->id, p->iq};
    const foc_ab_t iab = foc_inv_park(idq, sinf(th_e), cosf(th_e));
    foc_inv_clarke(iab, i_abc);
}

static float adc_quantise(float x, float range, int bits)
{
    const float lsb = 2.0f * range / (float)(1u << bits);
    const float q = roundf(x / lsb) * lsb;
    return foc_clampf(q, -range, range - lsb);
}

void plant_sample(plant_t *p, foc_inputs_t *in)
{
    float i[3];
    plant_phase_currents(p, i);
    for (int k = 0; k < 3; ++k) {
        const float x = i[k] + p->s.i_offset[k] + p->s.i_noise * rng_gauss(p);
        in->i_abc[k] = adc_quantise(x, p->s.i_range, p->s.adc_bits);
    }
    in->vbus = p->s.vbus + p->s.vbus_noise * rng_gauss(p);

    const double raw_d = (double)p->s.enc_dir * p->theta + (double)p->s.enc_offset;
    const float raw = foc_wrap_2pi((float)fmod(raw_d, TWO_PI_D));
    const float counts = (float)(1u << p->s.enc_bits);
    const float step = FOC_2PI / counts;
    in->theta_enc = foc_wrap_2pi(floorf(raw / step) * step);
}
