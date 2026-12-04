#include "sim/metrics.h"

#include <math.h>

float trace_get_iq(const trace_row_t *r) { return r->iq; }
float trace_get_id(const trace_row_t *r) { return r->id; }
float trace_get_vel(const trace_row_t *r) { return r->vel; }
float trace_get_pos(const trace_row_t *r) { return r->pos; }
float trace_get_pos_err(const trace_row_t *r) { return r->ref - r->pos; }
float trace_get_vel_err_est(const trace_row_t *r) { return r->vel_est - r->vel; }

int step_metrics(const trace_t *tr, trace_getter_t get, float t0, float t1, float y0, float y1,
                 step_metrics_t *m)
{
    const float span = y1 - y0;
    const float dir = (span >= 0.0f) ? 1.0f : -1.0f;
    const float mag = fabsf(span);

    float t10 = NAN;
    float t90 = NAN;
    float peak = 0.0f; /* max progress beyond y1, in the step direction */
    float t_settle = 0.0f;
    size_t first = tr->n;
    size_t last = 0;

    for (size_t k = 0; k < tr->n; ++k) {
        const trace_row_t *r = &tr->rows[k];
        if (r->t < t0 || r->t >= t1) {
            continue;
        }
        first = (k < first) ? k : first;
        last = k;
        const float y = get(r);
        const float progress = dir * (y - y0) / mag; /* 0 at start, 1 at target */
        if (isnan(t10) && progress >= 0.1f) {
            t10 = r->t;
        }
        if (isnan(t90) && progress >= 0.9f) {
            t90 = r->t;
        }
        const float beyond = dir * (y - y1);
        peak = (beyond > peak) ? beyond : peak;
        if (fabsf(y - y1) > 0.02f * mag) {
            t_settle = r->t - t0;
        }
    }
    if (first >= tr->n) {
        return -1;
    }

    /* mean over the last 20 % of the window */
    const size_t count = last - first + 1;
    size_t start = last + 1 - (count / 5 ? count / 5 : 1);
    float sum = 0.0f;
    for (size_t k = start; k <= last; ++k) {
        sum += get(&tr->rows[k]);
    }
    const float mean = sum / (float)(last - start + 1);

    m->rise_time = (isnan(t10) || isnan(t90)) ? NAN : (t90 - t10);
    m->overshoot_pct = 100.0f * peak / mag;
    m->settling_time = t_settle;
    m->ss_error = y1 - mean;
    return 0;
}

float trace_max_abs(const trace_t *tr, trace_getter_t get, float t0, float t1)
{
    float mx = 0.0f;
    for (size_t k = 0; k < tr->n; ++k) {
        const trace_row_t *r = &tr->rows[k];
        if (r->t >= t0 && r->t < t1) {
            const float a = fabsf(get(r));
            mx = (a > mx) ? a : mx;
        }
    }
    return mx;
}
