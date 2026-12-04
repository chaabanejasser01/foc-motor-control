/**
 * @file profiles.h
 * @brief Simulated motors. Values are typical for each motor class, not a
 *        specific product: replace them with your motor's datasheet or the
 *        results of the on-board calibration.
 */
#ifndef SIM_PROFILES_H
#define SIM_PROFILES_H

#include "foc/foc_calib.h"
#include "sim/plant.h"

typedef struct {
    const char *name;
    const char *description;
    motor_params_t motor;
    sensor_params_t sensors;

    float ts;           /**< PWM period [s] */
    unsigned outer_div; /**< velocity/position loop decimation */
    int substeps;       /**< plant integration sub-steps per period */

    float i_max, i_trip, vel_max, acc_max;
    float cur_bw_hz, vel_bw_hz;
    float kt_nom; /**< "datasheet" torque constant used for tuning [Nm/A] */
    float j_nom;  /**< "datasheet" inertia used for tuning [kg*m^2] */

    foc_calib_config_t cal;

    /* amplitudes for the demo scenarios */
    float demo_iq;   /**< [A] */
    float demo_vel;  /**< [rad/s] */
    float demo_load; /**< [Nm] */
} motor_profile_t;

extern const motor_profile_t PROFILE_GIMBAL;
extern const motor_profile_t PROFILE_DRONE;

/** Look a profile up by name ("gimbal", "drone"); NULL if unknown. */
const motor_profile_t *profile_find(const char *name);

#endif /* SIM_PROFILES_H */
