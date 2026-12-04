/**
 * @file foc_pi.h
 * @brief PI controller with output limits, feed-forward and anti-windup.
 */
#ifndef FOC_PI_H
#define FOC_PI_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;    /**< proportional gain */
    float ki;    /**< integral gain [1/s] (parallel form: u = kp*e + ki*int(e)) */
    float ts;    /**< sample time [s] */
    float integ; /**< integrator state (in output units) */
} foc_pi_t;

void foc_pi_init(foc_pi_t *pi, float kp, float ki, float ts);
void foc_pi_reset(foc_pi_t *pi);

/**
 * One controller step.
 *
 * Anti-windup uses conditional integration: the integrator is frozen while
 * the output is saturated *and* the error would push it further into
 * saturation. The integrator is also clamped to [lo, hi] so that a moving
 * limit (e.g. the q-axis voltage limit, which depends on v_d) cannot leave a
 * stale, oversized integral behind.
 *
 * @param err  setpoint - measurement
 * @param ff   feed-forward term added to the output before limiting
 * @param lo   lower output limit
 * @param hi   upper output limit
 * @return     limited controller output
 */
float foc_pi_step(foc_pi_t *pi, float err, float ff, float lo, float hi);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PI_H */
