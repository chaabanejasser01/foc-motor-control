/**
 * @file foc_svpwm.h
 * @brief Space-vector modulation (min/max zero-sequence injection).
 *
 * Min/max injection produces the same switching pattern as classic
 * sector-based SVPWM, with less code and no sector look-up. It extends the
 * linear modulation range from Vbus/2 (sine PWM) to Vbus/sqrt(3), i.e. about
 * 15 % more usable voltage.
 */
#ifndef FOC_SVPWM_H
#define FOC_SVPWM_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Convert a stationary-frame voltage command into three duty cycles.
 *
 * @param v_alpha  alpha-axis voltage [V]
 * @param v_beta   beta-axis voltage [V]
 * @param vbus     DC-link voltage [V] (must be > 0)
 * @param duty     output duty cycles in [0, 1] for phases a, b, c
 * @return 1 if the command exceeded the linear range and was clipped, else 0
 */
int foc_svpwm(float v_alpha, float v_beta, float vbus, float duty[3]);

#ifdef __cplusplus
}
#endif

#endif /* FOC_SVPWM_H */
