#include "foc/foc_controller.h"

#include "foc/foc_math.h"
#include "foc/foc_svpwm.h"

static void reset_loops(foc_t *f)
{
    foc_pi_reset(&f->pi_d);
    foc_pi_reset(&f->pi_q);
    foc_pi_reset(&f->pi_vel);
    f->vel_ramped = f->pll_vel;
    f->iq_cmd = 0.0f;
}

void foc_init(foc_t *f, const foc_config_t *cfg)
{
    f->cfg = *cfg;
    f->mode = FOC_MODE_IDLE;
    f->faults = 0u;
    f->iq_target = 0.0f;
    f->vel_target = 0.0f;
    f->tgt_turns = 0;
    f->tgt_phase = 0.0f;

    foc_pi_init(&f->pi_d, cfg->cur_kp, cfg->cur_ki, cfg->ts);
    foc_pi_init(&f->pi_q, cfg->cur_kp, cfg->cur_ki, cfg->ts);
    foc_pi_init(&f->pi_vel, cfg->vel_kp, cfg->vel_ki, cfg->ts * (float)cfg->outer_div);

    f->enc_init = 0;
    f->pll_turns = 0;
    f->pll_phase = 0.0f;
    f->pll_vel = 0.0f;
    /* critically damped 2nd-order PLL: s^2 + 2*wn*s + wn^2 */
    f->pll_kp = 2.0f * cfg->pll_bw;
    f->pll_ki = cfg->pll_bw * cfg->pll_bw;

    f->tick = 0u;
    f->tlm = (foc_telemetry_t){0};
    reset_loops(f);
}

void foc_set_mode(foc_t *f, foc_mode_t mode)
{
    if (mode == f->mode) {
        return;
    }
    if (mode != FOC_MODE_IDLE && f->faults != 0u) {
        return; /* faults must be cleared first */
    }
    if (mode == FOC_MODE_POSITION) {
        f->tgt_turns = f->pll_turns;
        f->tgt_phase = f->pll_phase;
    }
    if (f->mode == FOC_MODE_IDLE || mode == FOC_MODE_IDLE) {
        reset_loops(f);
    }
    f->mode = mode;
}

void foc_set_current(foc_t *f, float iq) { f->iq_target = iq; }
void foc_set_velocity(foc_t *f, float vel) { f->vel_target = vel; }
void foc_clear_faults(foc_t *f) { f->faults = 0u; }

void foc_set_position(foc_t *f, float pos)
{
    const float turns = floorf(pos / FOC_2PI);
    f->tgt_turns = (int32_t)turns;
    f->tgt_phase = pos - turns * FOC_2PI;
}

float foc_get_position(const foc_t *f)
{
    return (float)f->pll_turns * FOC_2PI + f->pll_phase;
}

float foc_get_velocity(const foc_t *f)
{
    return f->pll_vel;
}

float foc_position_error(const foc_t *f)
{
    /* integer turn difference is exact; only small floats are subtracted */
    return (float)(f->tgt_turns - f->pll_turns) * FOC_2PI + (f->tgt_phase - f->pll_phase);
}

/* Track the encoder with a PLL: gives a smooth velocity estimate and a
 * multi-turn position without differentiating a quantised angle. The PLL
 * works on the wrapped angle, so every float in it stays below 2*pi. */
static void update_estimator(foc_t *f, float theta_enc)
{
    const foc_config_t *c = &f->cfg;
    const float meas = foc_wrap_2pi(c->enc_dir * theta_enc);
    if (!f->enc_init) {
        f->enc_init = 1;
        f->pll_turns = 0;
        f->pll_phase = meas;
        f->pll_vel = 0.0f;
        return;
    }

    float ph = f->pll_phase + c->ts * f->pll_vel;
    const float err = foc_wrap_pi(meas - ph);
    ph += c->ts * f->pll_kp * err;
    f->pll_vel += c->ts * f->pll_ki * err;

    /* the phase moves far less than a turn per sample, so one check suffices */
    if (ph >= FOC_2PI) {
        ph -= FOC_2PI;
        f->pll_turns++;
    } else if (ph < 0.0f) {
        ph += FOC_2PI;
        f->pll_turns--;
    }
    f->pll_phase = ph;
}

static void check_faults(foc_t *f, const float i[3], float vbus)
{
    const foc_config_t *c = &f->cfg;
    for (int k = 0; k < 3; ++k) {
        if (fabsf(i[k]) > c->i_trip) {
            f->faults |= FOC_FAULT_OVERCURRENT;
        }
    }
    if (vbus > c->vbus_max) {
        f->faults |= FOC_FAULT_OVERVOLTAGE;
    }
    if (vbus < c->vbus_min) {
        f->faults |= FOC_FAULT_UNDERVOLTAGE;
    }
    if (fabsf(f->pll_vel) > c->vel_trip) {
        f->faults |= FOC_FAULT_OVERSPEED;
    }
}

static void outer_loops(foc_t *f)
{
    const foc_config_t *c = &f->cfg;
    const float ts_o = c->ts * (float)c->outer_div;
    float vel_sp;

    if (f->mode == FOC_MODE_POSITION) {
        /* P position loop, capped by a "can still brake in time" curve
         * v = sqrt(2*a*|e|) so moves end without overshoot at acc_max. */
        const float e = foc_position_error(f);
        const float v_p = c->pos_kp * fabsf(e);
        const float v_brake = sqrtf(2.0f * c->acc_max * fabsf(e));
        float v = (v_p < v_brake) ? v_p : v_brake;
        v = (v < c->vel_max) ? v : c->vel_max;
        vel_sp = foc_signf(e) * v;
    } else if (f->mode == FOC_MODE_VELOCITY) {
        vel_sp = foc_clampf(f->vel_target, -c->vel_max, c->vel_max);
    } else {
        f->iq_cmd = foc_clampf(f->iq_target, -c->i_max, c->i_max);
        return;
    }

    const float dv = c->acc_max * ts_o;
    f->vel_ramped += foc_clampf(vel_sp - f->vel_ramped, -dv, dv);
    f->iq_cmd = foc_pi_step(&f->pi_vel, f->vel_ramped - f->pll_vel, 0.0f, -c->i_max, c->i_max);
}

void foc_step(foc_t *f, const foc_inputs_t *in, foc_outputs_t *out)
{
    const foc_config_t *c = &f->cfg;

    float i[3];
    for (int k = 0; k < 3; ++k) {
        i[k] = in->i_abc[k] - c->i_offset[k];
    }

    update_estimator(f, in->theta_enc);
    check_faults(f, i, in->vbus);
    if (f->faults != 0u) {
        foc_set_mode(f, FOC_MODE_IDLE);
    }

    const float theta_e =
        foc_wrap_2pi((float)c->pole_pairs * c->enc_dir * in->theta_enc - c->enc_offset_e);
    const float s = sinf(theta_e);
    const float co = cosf(theta_e);
    const foc_dq_t idq = foc_park(foc_clarke3(i[0], i[1], i[2]), s, co);

    f->tlm.theta_e = theta_e;
    f->tlm.pos = foc_get_position(f);
    f->tlm.vel = f->pll_vel;
    f->tlm.id = idq.d;
    f->tlm.iq = idq.q;

    if (f->mode == FOC_MODE_IDLE) {
        reset_loops(f);
        out->duty[0] = out->duty[1] = out->duty[2] = 0.5f;
        out->enable = false;
        f->tlm.id_ref = f->tlm.iq_ref = 0.0f;
        f->tlm.vd = f->tlm.vq = 0.0f;
        f->tlm.vel_ref = 0.0f;
        f->tick++;
        return;
    }

    if ((f->tick % c->outer_div) == 0u) {
        outer_loops(f);
    }

    const float id_ref = 0.0f; /* surface PM motor: all current on q */
    const float iq_ref = f->iq_cmd;

    /* Voltage limit: radius of the circle inscribed in the SVPWM hexagon. */
    const float vmax = c->v_margin * in->vbus * FOC_INV_SQRT3;
    const float we = (float)c->pole_pairs * f->pll_vel;

    /* Decoupling feed-forward cancels the cross-coupling and back-EMF terms
     * of the dq motor model, so each PI only sees a simple R-L load. */
    const float ff_d = -we * c->ls * idq.q;
    const float ff_q = we * (c->ls * idq.d + c->flux);

    /* d axis gets priority over q when the voltage vector is limited. */
    const float vd = foc_pi_step(&f->pi_d, id_ref - idq.d, ff_d, -vmax, vmax);
    const float vq_lim = sqrtf(fmaxf(vmax * vmax - vd * vd, 0.0f));
    const float vq = foc_pi_step(&f->pi_q, iq_ref - idq.q, ff_q, -vq_lim, vq_lim);

    /* The voltage computed now is applied during the next PWM period, so on
     * average it acts 1.5 periods later. Rotate it ahead to compensate. */
    const float th_out = theta_e + 1.5f * we * c->ts;
    const foc_dq_t vdq = {vd, vq};
    const foc_ab_t vab = foc_inv_park(vdq, sinf(th_out), cosf(th_out));
    (void)foc_svpwm(vab.alpha, vab.beta, in->vbus, out->duty);
    out->enable = true;

    f->tlm.id_ref = id_ref;
    f->tlm.iq_ref = iq_ref;
    f->tlm.vd = vd;
    f->tlm.vq = vq;
    f->tlm.vel_ref = f->vel_ramped;
    f->tick++;
}
