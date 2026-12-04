/**
 * @file plant.h
 * @brief Simulated motor + inverter + sensors ("software in the loop").
 *
 * Motor: permanent-magnet synchronous machine in the rotor (dq) frame,
 *   did/dt = (vd - R id + we Lq iq) / Ld
 *   diq/dt = (vq - R iq - we Ld id - we flux) / Lq
 *   Te     = 1.5 p (flux iq + (Ld - Lq) id iq)
 *   J dw/dt = Te - B w - Tc tanh(w / w_s) - Tcog sin(Ncog theta) - Tload
 * integrated with RK4 at several sub-steps per PWM period.
 *
 * Inverter: averaged model (pole voltage = duty * Vbus); disabled gates are
 * modelled as an open circuit (currents forced to zero, rotor coasts).
 *
 * Sensors: ADC quantisation, gain-free offset and Gaussian noise on the three
 * phase currents; an absolute magnetic encoder with configurable resolution,
 * direction and mounting offset; noisy bus voltage.
 */
#ifndef SIM_PLANT_H
#define SIM_PLANT_H

#include <stdbool.h>
#include <stdint.h>

#include "foc/foc_types.h"

typedef struct {
    int pole_pairs;
    float rs;       /**< phase resistance [ohm] */
    float ld, lq;   /**< d/q inductance [H] */
    float flux;     /**< PM flux linkage [Wb] */
    float j;        /**< inertia [kg*m^2] */
    float b;        /**< viscous friction [Nm/(rad/s)] */
    float tc;       /**< Coulomb friction [Nm] */
    float cog_amp;  /**< cogging torque amplitude [Nm] */
    int cog_periods; /**< cogging periods per mechanical turn */
} motor_params_t;

typedef struct {
    float vbus;        /**< DC-link voltage [V] */
    float vbus_noise;  /**< [V rms] */
    float i_range;     /**< ADC full scale +/- [A] */
    int adc_bits;
    float i_noise;     /**< [A rms] */
    float i_offset[3]; /**< ADC offsets [A] */
    int enc_bits;
    float enc_dir;     /**< +1 / -1 */
    float enc_offset;  /**< mechanical mounting offset [rad] */
} sensor_params_t;

typedef struct {
    motor_params_t m;
    sensor_params_t s;
    float id, iq;  /**< true currents [A] */
    float omega;   /**< true mechanical speed [rad/s] */
    double theta;  /**< true mechanical position, unwrapped [rad] (double: the
                        simulator must not add float rounding of its own) */
    float te;      /**< electromagnetic torque [Nm] */
    bool locked;   /**< rotor mechanically blocked */
    uint32_t rng;
} plant_t;

void plant_init(plant_t *p, const motor_params_t *m, const sensor_params_t *s, float theta0,
                uint32_t seed);

/** Advance one PWM period of length dt with the given inverter state. */
void plant_step(plant_t *p, const foc_outputs_t *u, float t_load, float dt, int substeps);

/** Produce sensor readings for the current state. */
void plant_sample(plant_t *p, foc_inputs_t *in);

/** True electrical angle [0, 2pi). */
float plant_theta_e(const plant_t *p);

/** True phase currents. */
void plant_phase_currents(const plant_t *p, float i_abc[3]);

#endif /* SIM_PLANT_H */
