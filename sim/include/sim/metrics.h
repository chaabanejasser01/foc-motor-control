/**
 * @file metrics.h
 * @brief Step-response metrics computed from a simulation trace.
 */
#ifndef SIM_METRICS_H
#define SIM_METRICS_H

#include "sim/scenario.h"

typedef float (*trace_getter_t)(const trace_row_t *r);

typedef struct {
    float rise_time;     /**< 10 % -> 90 % [s] (NAN if never reached) */
    float overshoot_pct; /**< peak beyond the final value, % of the step */
    float settling_time; /**< time to stay within +/-2 % of the step [s] */
    float ss_error;      /**< final value - mean of the last 20 % of the window */
} step_metrics_t;

/**
 * Analyse a step from y0 to y1 applied at t0, using samples in [t0, t1).
 * Returns 0 on success, -1 if the window holds no samples.
 */
int step_metrics(const trace_t *tr, trace_getter_t get, float t0, float t1, float y0, float y1,
                 step_metrics_t *m);

/** Largest |get(row)| over [t0, t1). */
float trace_max_abs(const trace_t *tr, trace_getter_t get, float t0, float t1);

float trace_get_iq(const trace_row_t *r);
float trace_get_id(const trace_row_t *r);
float trace_get_vel(const trace_row_t *r);
float trace_get_pos(const trace_row_t *r);
float trace_get_pos_err(const trace_row_t *r); /**< ref - pos */
float trace_get_vel_err_est(const trace_row_t *r); /**< vel_est - vel */

#endif /* SIM_METRICS_H */
