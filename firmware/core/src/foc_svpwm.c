#include "foc/foc_svpwm.h"

#include "foc/foc_math.h"

int foc_svpwm(float v_alpha, float v_beta, float vbus, float duty[3])
{
    foc_ab_t vab = {v_alpha, v_beta};
    float v[3];
    foc_inv_clarke(vab, v);

    float vmax = v[0];
    float vmin = v[0];
    for (int k = 1; k < 3; ++k) {
        vmax = (v[k] > vmax) ? v[k] : vmax;
        vmin = (v[k] < vmin) ? v[k] : vmin;
    }

    /* Zero-sequence offset centres the three phase voltages in the bus. */
    const float v_off = -0.5f * (vmax + vmin);
    const float inv_vbus = 1.0f / vbus;

    int clipped = 0;
    for (int k = 0; k < 3; ++k) {
        float d = 0.5f + (v[k] + v_off) * inv_vbus;
        if (d < 0.0f || d > 1.0f) {
            clipped = 1;
        }
        duty[k] = foc_clampf(d, 0.0f, 1.0f);
    }
    return clipped;
}
