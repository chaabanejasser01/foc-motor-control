/**
 * @file scenario.h
 * @brief End-to-end simulation runs: calibrate -> auto-tune -> control.
 */
#ifndef SIM_SCENARIO_H
#define SIM_SCENARIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "foc/foc_calib.h"
#include "sim/profiles.h"

typedef enum {
    SCN_CALIBRATION = 0, /**< identification sequence only */
    SCN_CURRENT,         /**< q-axis current steps, rotor blocked */
    SCN_VELOCITY,        /**< speed steps, reversal and a load-torque step */
    SCN_POSITION,        /**< position moves and a load disturbance */
    SCN_COUNT
} scenario_id_t;

/** One logged sample. */
typedef struct {
    float t;         /**< [s] */
    float ref;       /**< reference of the active loop (A, rad/s or rad) */
    float pos;       /**< true mechanical position, relative to start [rad] */
    float pos_est;   /**< estimated position, relative to start [rad] */
    float vel;       /**< true speed [rad/s] */
    float vel_est;   /**< estimated speed [rad/s] */
    float id, iq;    /**< true dq currents [A] */
    float iq_ref;    /**< q current command [A] */
    float vd, vq;    /**< commanded voltages [V] */
    float ia, ib, ic; /**< true phase currents [A] */
    float t_load;    /**< applied load torque [Nm] */
    float aux;       /**< scenario-specific (calibration: command angle) */
} trace_row_t;

typedef struct {
    trace_row_t *rows;
    size_t n;
    size_t cap;
} trace_t;

typedef struct {
    uint32_t seed;
    float theta0;     /**< initial rotor angle [rad] */
    float enc_dir;    /**< override encoder direction (0 = profile default) */
    float enc_offset; /**< override encoder mounting offset (NAN = default) */
    unsigned log_div; /**< log every N PWM periods (0 = scenario default) */
} scenario_opts_t;

typedef struct {
    foc_calib_state_t cal_state;
    foc_calib_error_t cal_error;
    foc_calib_result_t cal;
    float true_offset_e;   /**< offset the calibration should have found [rad] */
    float offset_error_e;  /**< identified - true, wrapped [rad] */
    uint32_t faults;
    float max_phase_current; /**< peak |i| during the control phase [A] */
    float duration;          /**< simulated time of the control phase [s] */
} scenario_result_t;

scenario_opts_t scenario_default_opts(void);

/** Run a scenario. trace may be NULL. Returns 0 on success. */
int scenario_run(scenario_id_t id, const motor_profile_t *prof, const scenario_opts_t *opts,
                 trace_t *trace, scenario_result_t *res);

const char *scenario_name(scenario_id_t id);

void trace_init(trace_t *t);
void trace_free(trace_t *t);
int trace_write_csv(const trace_t *t, const char *path);

#endif /* SIM_SCENARIO_H */
