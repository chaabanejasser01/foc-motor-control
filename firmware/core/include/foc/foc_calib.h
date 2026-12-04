/**
 * @file foc_calib.h
 * @brief Automatic motor and sensor identification, run once at start-up.
 *
 * Sequence (each step is one state of a non-blocking state machine, driven
 * from the same PWM interrupt as the controller):
 *
 *  1. ADC_OFFSET  outputs off, average the zero-current ADC readings
 *  2. ALIGN       ramp a current vector at electrical angle 0; the rotor
 *                 snaps to it (d axis aligned with phase a)
 *  3. RESISTANCE  hold the current with an integral loop: R = V / I
 *  4. INDUCTANCE  add a +/-V square wave each period: L = V*Ts / |di|
 *  5. SWEEP_FWD   rotate the current vector N electrical turns forward;
 *                 encoder travel gives the direction and the pole-pair count
 *  6. SETTLE_FWD  hold at angle 0, record the encoder -> electrical offset
 *  7. SWEEP_BWD / SETTLE_BWD  same in reverse; averaging both offsets
 *                 cancels the error from friction (the rotor lags the field
 *                 in the direction it came from)
 */
#ifndef FOC_CALIB_H
#define FOC_CALIB_H

#include <stdint.h>

#include "foc/foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float ts;            /**< PWM period [s] */
    int pole_pairs;      /**< expected pole pairs, 0 = unknown (estimate only) */
    float i_cal;         /**< calibration current [A] */
    float v_max;         /**< voltage limit during calibration [V] */
    float v_ind;         /**< inductance test square-wave amplitude [V] */
    float ki_cal;        /**< integral gain of the calibration current loop [V/(A*s)] */
    int sweep_turns_e;   /**< electrical turns for the direction test */
    float sweep_speed_e; /**< sweep speed [electrical rad/s] */
} foc_calib_config_t;

typedef enum {
    FOC_CAL_ADC_OFFSET = 0,
    FOC_CAL_ALIGN,
    FOC_CAL_RESISTANCE,
    FOC_CAL_INDUCTANCE,
    FOC_CAL_SWEEP_FWD,
    FOC_CAL_SETTLE_FWD,
    FOC_CAL_SWEEP_BWD,
    FOC_CAL_SETTLE_BWD,
    FOC_CAL_DONE,
    FOC_CAL_ERROR
} foc_calib_state_t;

typedef enum {
    FOC_CAL_ERR_NONE = 0,
    FOC_CAL_ERR_NO_CURRENT,    /**< voltage limit hit before reaching i_cal (open phase?) */
    FOC_CAL_ERR_R_RANGE,       /**< resistance outside plausible range */
    FOC_CAL_ERR_L_RANGE,       /**< inductance outside plausible range */
    FOC_CAL_ERR_NO_MOTION,     /**< encoder did not move during the sweep */
    FOC_CAL_ERR_POLE_PAIRS     /**< measured pole pairs differ from the expected value */
} foc_calib_error_t;

typedef struct {
    float i_offset[3];  /**< ADC offsets [A] */
    float r_phase;      /**< phase resistance [ohm] */
    float l_phase;      /**< phase (d-axis) inductance [H] */
    float enc_dir;      /**< +1 / -1 */
    int pole_pairs;     /**< measured pole pairs */
    float enc_offset_e; /**< electrical offset [rad] */
} foc_calib_result_t;

typedef struct {
    foc_calib_config_t cfg;
    foc_calib_state_t state;
    foc_calib_error_t error;
    uint32_t n; /**< samples spent in the current state */

    float v_d;       /**< voltage along the command axis [V] */
    float theta_cmd; /**< command angle [electrical rad] */
    float i_d;       /**< current along the command axis [A] (telemetry) */

    float acc_i[3];
    float acc_v, acc_cur, acc_di;
    uint32_t acc_n;
    float i_prev;
    float sign;

    float enc_prev, enc_unwrapped, enc_start;
    float off_s, off_c; /**< accumulated sin/cos of the offset estimate */

    foc_calib_result_t res;
} foc_calib_t;

void foc_calib_start(foc_calib_t *cal, const foc_calib_config_t *cfg);

/**
 * Run one PWM period of the calibration.
 * @return 1 while running, 0 when finished (check cal->state for DONE/ERROR)
 */
int foc_calib_step(foc_calib_t *cal, const foc_inputs_t *in, foc_outputs_t *out);

const char *foc_calib_error_str(foc_calib_error_t err);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CALIB_H */
