#include "foc/foc_tuning.h"

#include "foc/foc_math.h"

foc_gains_t foc_tune(float r_phase, float l_phase, float kt, float j, float cur_bw_hz,
                     float vel_bw_hz)
{
    const float wc = FOC_2PI * cur_bw_hz;
    const float wv = FOC_2PI * vel_bw_hz;
    foc_gains_t g;
    g.cur_kp = l_phase * wc;
    g.cur_ki = r_phase * wc;
    g.vel_kp = j * wv / kt;
    g.vel_ki = g.vel_kp * wv * 0.25f;
    g.pos_kp = wv * 0.25f;
    g.pll_bw = 5.0f * wv;
    return g;
}

float foc_kt_from_flux(int pole_pairs, float flux)
{
    return 1.5f * (float)pole_pairs * flux;
}

float foc_flux_from_kv(int pole_pairs, float kv_rpm_per_volt)
{
    /* KV relates speed to the peak line-to-line back-EMF:
     *   V_ll_peak = sqrt(3) * p * flux * w_mech,  w_mech = KV * 2*pi/60 per volt */
    const float ke_ll = 60.0f / (FOC_2PI * kv_rpm_per_volt);
    return ke_ll / (FOC_SQRT3 * (float)pole_pairs);
}
