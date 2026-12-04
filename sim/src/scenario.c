#include "sim/scenario.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "foc/foc_controller.h"
#include "foc/foc_math.h"
#include "foc/foc_tuning.h"

static const char *const NAMES[SCN_COUNT] = {"calibration", "current", "velocity", "position"};

const char *scenario_name(scenario_id_t id)
{
    return (id < SCN_COUNT) ? NAMES[id] : "unknown";
}

void trace_init(trace_t *t)
{
    t->rows = NULL;
    t->n = 0;
    t->cap = 0;
}

void trace_free(trace_t *t)
{
    free(t->rows);
    trace_init(t);
}

static void trace_push(trace_t *t, const trace_row_t *r)
{
    if (t == NULL) {
        return;
    }
    if (t->n == t->cap) {
        const size_t cap = t->cap ? 2 * t->cap : 1024;
        trace_row_t *p = realloc(t->rows, cap * sizeof *p);
        if (p == NULL) {
            return; /* drop samples rather than crash */
        }
        t->rows = p;
        t->cap = cap;
    }
    t->rows[t->n++] = *r;
}

int trace_write_csv(const trace_t *t, const char *path)
{
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        return -1;
    }
    fprintf(f, "t,ref,pos,pos_est,vel,vel_est,id,iq,iq_ref,vd,vq,ia,ib,ic,t_load,aux\n");
    for (size_t k = 0; k < t->n; ++k) {
        const trace_row_t *r = &t->rows[k];
        fprintf(f, "%.6f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                (double)r->t, (double)r->ref, (double)r->pos, (double)r->pos_est, (double)r->vel,
                (double)r->vel_est, (double)r->id, (double)r->iq, (double)r->iq_ref, (double)r->vd,
                (double)r->vq, (double)r->ia, (double)r->ib, (double)r->ic, (double)r->t_load,
                (double)r->aux);
    }
    return fclose(f);
}

scenario_opts_t scenario_default_opts(void)
{
    scenario_opts_t o;
    o.seed = 1u;
    o.theta0 = 0.3f;
    o.enc_dir = 0.0f;
    o.enc_offset = NAN;
    o.log_div = 0u;
    return o;
}

/* ---- reference schedules ------------------------------------------------ */

typedef struct {
    float ref;
    float t_load;
} schedule_t;

static float scenario_duration(scenario_id_t id)
{
    switch (id) {
    case SCN_CURRENT: return 0.05f;
    case SCN_VELOCITY: return 2.0f;
    case SCN_POSITION: return 2.5f;
    default: return 0.0f;
    }
}

static schedule_t schedule(scenario_id_t id, const motor_profile_t *p, float t)
{
    schedule_t s = {0.0f, 0.0f};
    switch (id) {
    case SCN_CURRENT:
        if (t >= 0.005f && t < 0.025f) {
            s.ref = p->demo_iq;
        } else if (t >= 0.025f && t < 0.045f) {
            s.ref = -0.6f * p->demo_iq;
        }
        break;
    case SCN_VELOCITY:
        if (t >= 0.1f && t < 1.0f) {
            s.ref = p->demo_vel;
        } else if (t >= 1.0f && t < 1.6f) {
            s.ref = -p->demo_vel;
        }
        if (t >= 0.5f && t < 0.8f) {
            s.t_load = p->demo_load;
        }
        break;
    case SCN_POSITION:
        if (t >= 0.1f && t < 0.6f) {
            s.ref = 0.5f * FOC_PI;
        } else if (t >= 0.6f && t < 1.1f) {
            s.ref = -FOC_PI;
        } else if (t >= 1.1f) {
            s.ref = 4.0f * FOC_PI;
        }
        if (t >= 1.9f && t < 2.2f) {
            s.t_load = 0.5f * p->demo_load;
        }
        break;
    default:
        break;
    }
    return s;
}

/* ---- run ---------------------------------------------------------------- */

int scenario_run(scenario_id_t id, const motor_profile_t *prof, const scenario_opts_t *opts_in,
                 trace_t *trace, scenario_result_t *res)
{
    const scenario_opts_t opts = opts_in ? *opts_in : scenario_default_opts();
    scenario_result_t r_local;
    scenario_result_t *r = res ? res : &r_local;
    *r = (scenario_result_t){0};

    sensor_params_t sensors = prof->sensors;
    if (opts.enc_dir != 0.0f) {
        sensors.enc_dir = opts.enc_dir;
    }
    if (!isnan(opts.enc_offset)) {
        sensors.enc_offset = opts.enc_offset;
    }
    const int pp = prof->motor.pole_pairs;
    r->true_offset_e = foc_wrap_2pi((float)pp * sensors.enc_dir * sensors.enc_offset);

    plant_t pl;
    plant_init(&pl, &prof->motor, &sensors, opts.theta0, opts.seed);

    const float ts = prof->ts;
    foc_inputs_t in;
    foc_outputs_t applied = {{0.5f, 0.5f, 0.5f}, false};
    foc_outputs_t next = applied;

    /* ---- 1. calibration ---- */
    foc_calib_t cal;
    foc_calib_start(&cal, &prof->cal);
    const unsigned cal_log_div = opts.log_div ? opts.log_div : 5u;
    unsigned k = 0;
    int running = 1;
    while (running && (float)k * ts < 10.0f) {
        plant_sample(&pl, &in);
        running = foc_calib_step(&cal, &in, &next);
        if (id == SCN_CALIBRATION && (k % cal_log_div) == 0u) {
            float i_abc[3];
            plant_phase_currents(&pl, i_abc);
            trace_row_t row = {0};
            row.t = (float)k * ts;
            row.ref = (float)cal.state;
            row.pos = (float)((double)pp * pl.theta); /* true electrical angle, unwrapped */
            row.vel = pl.omega;
            row.id = pl.id;
            row.iq = pl.iq;
            row.vd = cal.v_d;
            row.ia = i_abc[0];
            row.ib = i_abc[1];
            row.ic = i_abc[2];
            row.aux = cal.theta_cmd;
            trace_push(trace, &row);
        }
        plant_step(&pl, &applied, 0.0f, ts, prof->substeps);
        applied = next;
        ++k;
    }
    r->cal_state = cal.state;
    r->cal_error = cal.error;
    r->cal = cal.res;
    r->offset_error_e = foc_wrap_pi(cal.res.enc_offset_e - r->true_offset_e);
    if (cal.state != FOC_CAL_DONE) {
        return 1;
    }
    if (id == SCN_CALIBRATION) {
        return 0;
    }

    /* ---- 2. auto-tuning from identified R, L ---- */
    const foc_gains_t g = foc_tune(cal.res.r_phase, cal.res.l_phase, prof->kt_nom, prof->j_nom,
                                   prof->cur_bw_hz, prof->vel_bw_hz);
    foc_config_t cfg = {0};
    cfg.ts = ts;
    cfg.outer_div = prof->outer_div;
    cfg.pole_pairs = cal.res.pole_pairs;
    cfg.enc_dir = cal.res.enc_dir;
    cfg.enc_offset_e = cal.res.enc_offset_e;
    for (int j = 0; j < 3; ++j) {
        cfg.i_offset[j] = cal.res.i_offset[j];
    }
    cfg.ls = cal.res.l_phase;
    cfg.flux = prof->kt_nom / (1.5f * (float)cal.res.pole_pairs);
    cfg.cur_kp = g.cur_kp;
    cfg.cur_ki = g.cur_ki;
    cfg.i_max = prof->i_max;
    cfg.v_margin = 0.95f;
    cfg.vel_kp = g.vel_kp;
    cfg.vel_ki = g.vel_ki;
    cfg.vel_max = prof->vel_max;
    cfg.acc_max = prof->acc_max;
    cfg.pos_kp = g.pos_kp;
    cfg.pll_bw = g.pll_bw;
    cfg.i_trip = prof->i_trip;
    cfg.vbus_min = 0.5f * sensors.vbus;
    cfg.vbus_max = 1.5f * sensors.vbus;
    cfg.vel_trip = 1.5f * prof->vel_max;

    foc_t foc;
    foc_init(&foc, &cfg);

    if (id == SCN_CURRENT) {
        pl.locked = true;
        pl.omega = 0.0f;
    }

    /* let the estimator lock on before enabling the loops */
    for (int j = 0; j < 20; ++j) {
        plant_sample(&pl, &in);
        foc_step(&foc, &in, &next);
        plant_step(&pl, &applied, 0.0f, ts, prof->substeps);
        applied = next;
    }
    foc_set_mode(&foc, id == SCN_CURRENT    ? FOC_MODE_CURRENT
                       : id == SCN_VELOCITY ? FOC_MODE_VELOCITY
                                            : FOC_MODE_POSITION);

    /* ---- 3. control run ---- */
    const double theta_start = pl.theta;
    const float pos_est_start = foc_get_position(&foc);
    const unsigned log_div = opts.log_div ? opts.log_div : (id == SCN_CURRENT ? 1u : 10u);
    const unsigned n_steps = (unsigned)(scenario_duration(id) / ts + 0.5f);

    for (unsigned n = 0; n < n_steps; ++n) {
        const float t = (float)n * ts;
        const schedule_t s = schedule(id, prof, t);
        switch (id) {
        case SCN_CURRENT: foc_set_current(&foc, s.ref); break;
        case SCN_VELOCITY: foc_set_velocity(&foc, s.ref); break;
        case SCN_POSITION: foc_set_position(&foc, pos_est_start + s.ref); break;
        default: break;
        }

        plant_sample(&pl, &in);
        foc_step(&foc, &in, &next);

        float i_abc[3];
        plant_phase_currents(&pl, i_abc);
        for (int j = 0; j < 3; ++j) {
            const float a = fabsf(i_abc[j]);
            r->max_phase_current = (a > r->max_phase_current) ? a : r->max_phase_current;
        }

        if ((n % log_div) == 0u) {
            trace_row_t row;
            row.t = t;
            row.ref = s.ref;
            row.pos = (float)(pl.theta - theta_start);
            row.pos_est = foc_get_position(&foc) - pos_est_start;
            row.vel = pl.omega;
            row.vel_est = foc.pll_vel;
            row.id = pl.id;
            row.iq = pl.iq;
            row.iq_ref = foc.tlm.iq_ref;
            row.vd = foc.tlm.vd;
            row.vq = foc.tlm.vq;
            row.ia = i_abc[0];
            row.ib = i_abc[1];
            row.ic = i_abc[2];
            row.t_load = s.t_load;
            row.aux = foc.tlm.vel_ref;
            trace_push(trace, &row);
        }

        plant_step(&pl, &applied, s.t_load, ts, prof->substeps);
        applied = next;
    }
    r->faults = foc.faults;
    r->duration = (float)n_steps * ts;
    return foc.faults ? 2 : 0;
}
