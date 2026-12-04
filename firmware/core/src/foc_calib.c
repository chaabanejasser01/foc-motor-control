#include "foc/foc_calib.h"

#include "foc/foc_math.h"
#include "foc/foc_svpwm.h"

/* State durations [s] */
#define T_ADC_OFFSET 0.05f
#define T_ALIGN_RAMP 0.30f
#define T_ALIGN      1.00f
#define T_RESISTANCE 0.30f
#define T_INDUCTANCE 0.10f
#define T_SETTLE     0.50f
#define T_SETTLE_AVG 0.10f /* averaging window at the end of each settle */

static uint32_t samples(const foc_calib_t *cal, float t)
{
    return (uint32_t)(t / cal->cfg.ts + 0.5f);
}

static void enter(foc_calib_t *cal, foc_calib_state_t s)
{
    cal->state = s;
    cal->n = 0u;
    cal->acc_v = cal->acc_cur = cal->acc_di = 0.0f;
    cal->acc_n = 0u;
}

static void fail(foc_calib_t *cal, foc_calib_error_t e)
{
    cal->error = e;
    enter(cal, FOC_CAL_ERROR);
}

static void outputs_off(foc_outputs_t *out)
{
    out->duty[0] = out->duty[1] = out->duty[2] = 0.5f;
    out->enable = false;
}

void foc_calib_start(foc_calib_t *cal, const foc_calib_config_t *cfg)
{
    *cal = (foc_calib_t){0};
    cal->cfg = *cfg;
    cal->sign = 1.0f;
    enter(cal, FOC_CAL_ADC_OFFSET);
}

const char *foc_calib_error_str(foc_calib_error_t err)
{
    switch (err) {
    case FOC_CAL_ERR_NONE: return "none";
    case FOC_CAL_ERR_NO_CURRENT: return "could not reach calibration current";
    case FOC_CAL_ERR_R_RANGE: return "resistance out of range";
    case FOC_CAL_ERR_L_RANGE: return "inductance out of range";
    case FOC_CAL_ERR_NO_MOTION: return "encoder did not move";
    case FOC_CAL_ERR_POLE_PAIRS: return "pole-pair mismatch";
    }
    return "unknown";
}

/* Electrical offset implied by the current encoder reading, assuming the
 * rotor d axis sits at electrical angle 0. */
static void accumulate_offset(foc_calib_t *cal, float theta_enc)
{
    const float th = (float)cal->res.pole_pairs * cal->res.enc_dir * theta_enc;
    cal->off_s += sinf(th);
    cal->off_c += cosf(th);
}

int foc_calib_step(foc_calib_t *cal, const foc_inputs_t *in, foc_outputs_t *out)
{
    const foc_calib_config_t *c = &cal->cfg;

    if (cal->state == FOC_CAL_DONE || cal->state == FOC_CAL_ERROR) {
        outputs_off(out);
        return 0;
    }

    /* Track the encoder (unwrapped, raw direction). */
    if (cal->state == FOC_CAL_ADC_OFFSET && cal->n == 0u) {
        cal->enc_prev = in->theta_enc;
        cal->enc_unwrapped = 0.0f;
    }
    cal->enc_unwrapped += foc_wrap_pi(in->theta_enc - cal->enc_prev);
    cal->enc_prev = in->theta_enc;

    /* 1. ADC offsets: outputs disabled, no current can flow. */
    if (cal->state == FOC_CAL_ADC_OFFSET) {
        if (cal->n >= 10u) { /* skip a few samples after start */
            for (int k = 0; k < 3; ++k) {
                cal->acc_i[k] += in->i_abc[k];
            }
            cal->acc_n++;
        }
        if (++cal->n >= samples(cal, T_ADC_OFFSET)) {
            for (int k = 0; k < 3; ++k) {
                cal->res.i_offset[k] = cal->acc_i[k] / (float)cal->acc_n;
            }
            enter(cal, FOC_CAL_ALIGN);
        }
        outputs_off(out);
        return 1;
    }

    /* Current along the command axis. */
    float i[3];
    for (int k = 0; k < 3; ++k) {
        i[k] = in->i_abc[k] - cal->res.i_offset[k];
    }
    const foc_ab_t iab = foc_clarke3(i[0], i[1], i[2]);
    const float s = sinf(cal->theta_cmd);
    const float co = cosf(cal->theta_cmd);
    const float i_d = foc_park(iab, s, co).d;
    cal->i_d = i_d;

    /* Integral current loop on the command axis (frozen while measuring L). */
    float i_target = c->i_cal;
    if (cal->state == FOC_CAL_ALIGN) {
        const float ramp = (float)cal->n / (float)samples(cal, T_ALIGN_RAMP);
        i_target = c->i_cal * foc_clampf(ramp, 0.0f, 1.0f);
    }
    if (cal->state != FOC_CAL_INDUCTANCE) {
        cal->v_d += c->ki_cal * c->ts * (i_target - i_d);
        cal->v_d = foc_clampf(cal->v_d, -c->v_max, c->v_max);
    }
    float v_cmd = cal->v_d;

    switch (cal->state) {
    case FOC_CAL_ALIGN:
        if (++cal->n >= samples(cal, T_ALIGN)) {
            if (cal->v_d >= c->v_max && i_d < 0.5f * c->i_cal) {
                fail(cal, FOC_CAL_ERR_NO_CURRENT);
                break;
            }
            enter(cal, FOC_CAL_RESISTANCE);
        }
        break;

    case FOC_CAL_RESISTANCE:
        cal->acc_v += cal->v_d;
        cal->acc_cur += i_d;
        cal->acc_n++;
        if (++cal->n >= samples(cal, T_RESISTANCE)) {
            const float r = cal->acc_v / cal->acc_cur;
            cal->res.r_phase = r;
            if (!(r > 0.01f && r < 100.0f)) {
                fail(cal, FOC_CAL_ERR_R_RANGE);
                break;
            }
            cal->i_prev = i_d;
            enter(cal, FOC_CAL_INDUCTANCE);
        }
        break;

    case FOC_CAL_INDUCTANCE:
        /* Alternate +V / -V on top of the holding voltage. Over one period
         * di = V*Ts/L (the R*i term averages out), independent of which
         * sample the alternation is aligned with. */
        v_cmd += cal->sign * c->v_ind;
        cal->sign = -cal->sign;
        if (cal->n >= 4u) {
            cal->acc_di += fabsf(i_d - cal->i_prev);
            cal->acc_n++;
        }
        cal->i_prev = i_d;
        if (++cal->n >= samples(cal, T_INDUCTANCE)) {
            const float l = c->v_ind * c->ts / (cal->acc_di / (float)cal->acc_n);
            cal->res.l_phase = l;
            if (!(l > 1e-6f && l < 0.1f)) {
                fail(cal, FOC_CAL_ERR_L_RANGE);
                break;
            }
            cal->enc_start = cal->enc_unwrapped;
            enter(cal, FOC_CAL_SWEEP_FWD);
        }
        break;

    case FOC_CAL_SWEEP_FWD: {
        const float end = FOC_2PI * (float)c->sweep_turns_e;
        cal->theta_cmd += c->sweep_speed_e * c->ts;
        if (cal->theta_cmd >= end) {
            cal->theta_cmd = end;
            enter(cal, FOC_CAL_SETTLE_FWD);
        }
        break;
    }

    case FOC_CAL_SETTLE_FWD:
        cal->n++;
        if (cal->n == samples(cal, T_SETTLE)) {
            const float travel = cal->enc_unwrapped - cal->enc_start;
            const float expected_min = FOC_2PI * (float)c->sweep_turns_e / 64.0f;
            if (fabsf(travel) < expected_min) {
                fail(cal, FOC_CAL_ERR_NO_MOTION);
                break;
            }
            cal->res.enc_dir = (travel > 0.0f) ? 1.0f : -1.0f;
            const float pp = FOC_2PI * (float)c->sweep_turns_e / fabsf(travel);
            cal->res.pole_pairs = (int)(pp + 0.5f);
            if (c->pole_pairs > 0 && cal->res.pole_pairs != c->pole_pairs) {
                fail(cal, FOC_CAL_ERR_POLE_PAIRS);
                break;
            }
            cal->off_s = cal->off_c = 0.0f;
        } else if (cal->n > samples(cal, T_SETTLE)) {
            accumulate_offset(cal, in->theta_enc);
            if (cal->n >= samples(cal, T_SETTLE + T_SETTLE_AVG)) {
                enter(cal, FOC_CAL_SWEEP_BWD);
            }
        }
        break;

    case FOC_CAL_SWEEP_BWD:
        cal->theta_cmd -= c->sweep_speed_e * c->ts;
        if (cal->theta_cmd <= 0.0f) {
            cal->theta_cmd = 0.0f;
            enter(cal, FOC_CAL_SETTLE_BWD);
        }
        break;

    case FOC_CAL_SETTLE_BWD:
        if (++cal->n > samples(cal, T_SETTLE)) {
            accumulate_offset(cal, in->theta_enc);
        }
        if (cal->n >= samples(cal, T_SETTLE + T_SETTLE_AVG)) {
            /* circular mean of the forward and backward offset readings */
            cal->res.enc_offset_e = foc_wrap_2pi(atan2f(cal->off_s, cal->off_c));
            enter(cal, FOC_CAL_DONE);
            outputs_off(out);
            return 0;
        }
        break;

    default:
        break;
    }

    if (cal->state == FOC_CAL_ERROR) {
        outputs_off(out);
        return 0;
    }

    const foc_ab_t vab = {v_cmd * co, v_cmd * s};
    (void)foc_svpwm(vab.alpha, vab.beta, in->vbus, out->duty);
    out->enable = true;
    return 1;
}
