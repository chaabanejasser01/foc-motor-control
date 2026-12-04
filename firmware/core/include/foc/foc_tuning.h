/**
 * @file foc_tuning.h
 * @brief Controller gains computed from motor parameters and target
 *        bandwidths, so a new motor needs no manual trial-and-error tuning.
 *
 * Current loop (plant 1/(R + sL)), pole-zero cancellation:
 *     kp = L * wc,  ki = R * wc   ->  closed loop ~ wc / (s + wc)
 *
 * Velocity loop (plant Kt / (J s)), with Kt = 1.5 * p * flux:
 *     kp = J * wv / Kt,  ki = kp * wv / 4   (PI zero a factor 4 below crossover)
 *
 * Position loop: kp = wv / 4, PLL bandwidth = 5 * wv.
 */
#ifndef FOC_TUNING_H
#define FOC_TUNING_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float cur_kp, cur_ki;
    float vel_kp, vel_ki;
    float pos_kp;
    float pll_bw;
} foc_gains_t;

/**
 * @param r_phase    phase resistance [ohm]
 * @param l_phase    phase inductance [H]
 * @param kt         torque constant [Nm/A]
 * @param j          total inertia [kg*m^2]
 * @param cur_bw_hz  current-loop bandwidth [Hz] (rule of thumb: <= f_pwm / 20)
 * @param vel_bw_hz  velocity-loop bandwidth [Hz] (rule of thumb: <= cur_bw / 10)
 */
foc_gains_t foc_tune(float r_phase, float l_phase, float kt, float j, float cur_bw_hz,
                     float vel_bw_hz);

/** Torque constant from pole pairs and flux linkage: Kt = 1.5 * p * flux. */
float foc_kt_from_flux(int pole_pairs, float flux);

/** PM flux linkage from the motor's KV rating [rpm/V]. */
float foc_flux_from_kv(int pole_pairs, float kv_rpm_per_volt);

#ifdef __cplusplus
}
#endif

#endif /* FOC_TUNING_H */
