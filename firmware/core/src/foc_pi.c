#include "foc/foc_pi.h"

#include "foc/foc_math.h"

void foc_pi_init(foc_pi_t *pi, float kp, float ki, float ts)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->ts = ts;
    pi->integ = 0.0f;
}

void foc_pi_reset(foc_pi_t *pi)
{
    pi->integ = 0.0f;
}

float foc_pi_step(foc_pi_t *pi, float err, float ff, float lo, float hi)
{
    const float u = pi->kp * err + pi->integ + ff;
    const float y = foc_clampf(u, lo, hi);

    const int pushing_high = (u > hi) && (err > 0.0f);
    const int pushing_low  = (u < lo) && (err < 0.0f);
    if (!pushing_high && !pushing_low) {
        pi->integ += pi->ki * pi->ts * err;
    }
    pi->integ = foc_clampf(pi->integ, lo, hi);
    return y;
}
