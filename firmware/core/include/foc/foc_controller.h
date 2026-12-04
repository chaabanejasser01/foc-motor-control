/**
 * @file foc_controller.h
 * @brief Field-oriented controller: cascaded current / velocity / position
 *        loops, encoder PLL, and protection.
 *
 * Call foc_step() once per PWM period (typically from the ADC end-of-
 * conversion interrupt). The current loop runs every call; the velocity and
 * position loops run every cfg.outer_div calls.
 *
 *   pos_ref --[P + sqrt profile]--> vel_ref --[accel limit]--[PI]--> iq_ref
 *   iq_ref, id_ref=0 --[PI d/q + decoupling]--> vd, vq --[inv Park]--[SVPWM]--> duty
 */
#ifndef FOC_CONTROLLER_H
#define FOC_CONTROLLER_H

#include <stdint.h>

#include "foc/foc_pi.h"
#include "foc/foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FOC_MODE_IDLE = 0, /**< outputs disabled */
    FOC_MODE_CURRENT,  /**< torque (q-axis current) control */
    FOC_MODE_VELOCITY, /**< speed control */
    FOC_MODE_POSITION  /**< position control */
} foc_mode_t;

enum {
    FOC_FAULT_OVERCURRENT  = 1u << 0,
    FOC_FAULT_OVERVOLTAGE  = 1u << 1,
    FOC_FAULT_UNDERVOLTAGE = 1u << 2,
    FOC_FAULT_OVERSPEED    = 1u << 3
};

typedef struct {
    /* timing */
    float ts;           /**< current-loop period [s] */
    uint32_t outer_div; /**< velocity/position loops run every N steps */

    /* motor and sensors */
    int pole_pairs;
    float enc_dir;      /**< +1 or -1: encoder direction vs. electrical rotation */
    float enc_offset_e; /**< electrical angle offset [rad] */
    float i_offset[3];  /**< ADC zero-current offsets [A] */
    float ls;           /**< phase inductance [H], used for decoupling (0 = off) */
    float flux;         /**< PM flux linkage [Wb], back-EMF feed-forward (0 = off) */

    /* current loop */
    float cur_kp; /**< [V/A] */
    float cur_ki; /**< [V/(A*s)] */
    float i_max;  /**< q-axis current command limit [A] */
    float v_margin; /**< fraction of the linear voltage range to use (e.g. 0.95) */

    /* velocity loop (mechanical rad/s) */
    float vel_kp;  /**< [A/(rad/s)] */
    float vel_ki;  /**< [A/rad] */
    float vel_max; /**< [rad/s] */
    float acc_max; /**< [rad/s^2] */

    /* position loop */
    float pos_kp; /**< [1/s] */

    /* encoder PLL */
    float pll_bw; /**< natural frequency [rad/s] */

    /* protection */
    float i_trip;   /**< phase over-current trip [A] */
    float vbus_min; /**< [V] */
    float vbus_max; /**< [V] */
    float vel_trip; /**< over-speed trip [rad/s] */
} foc_config_t;

/** Signals exposed for logging / telemetry. */
typedef struct {
    float theta_e; /**< electrical angle used by the current loop [rad] */
    float pos;     /**< estimated multi-turn mechanical position [rad] */
    float vel;     /**< estimated mechanical velocity [rad/s] */
    float id, iq;  /**< measured d/q currents [A] */
    float id_ref, iq_ref;
    float vd, vq;  /**< commanded d/q voltages [V] */
    float vel_ref; /**< velocity setpoint after profiling [rad/s] */
} foc_telemetry_t;

typedef struct {
    foc_config_t cfg;
    foc_mode_t mode;
    uint32_t faults;

    /* user targets (position kept as whole turns + angle, like the estimate) */
    float iq_target;
    float vel_target;
    int32_t tgt_turns;
    float tgt_phase;

    /* outer-loop state */
    float vel_ramped;
    float iq_cmd;

    foc_pi_t pi_d;
    foc_pi_t pi_q;
    foc_pi_t pi_vel;

    /* Encoder PLL. The multi-turn position is stored as whole turns plus the
     * angle within the turn: a single float would lose resolution as the
     * shaft keeps turning (at 1000 rad its step is already ~1e-4 rad), which
     * shows up as velocity-estimate noise after long runs. */
    int enc_init;
    int32_t pll_turns;
    float pll_phase; /**< [0, 2*pi) */
    float pll_vel;   /**< [rad/s] */
    float pll_kp;
    float pll_ki;

    uint32_t tick;
    foc_telemetry_t tlm;
} foc_t;

void foc_init(foc_t *f, const foc_config_t *cfg);

/** Change mode. Entering POSITION holds the current position. */
void foc_set_mode(foc_t *f, foc_mode_t mode);

void foc_set_current(foc_t *f, float iq);
void foc_set_velocity(foc_t *f, float vel);
void foc_set_position(foc_t *f, float pos);

/** Estimated multi-turn position [rad] and velocity [rad/s]. */
float foc_get_position(const foc_t *f);
float foc_get_velocity(const foc_t *f);

/** Position target minus estimated position [rad], computed without
 *  precision loss even far from the origin. */
float foc_position_error(const foc_t *f);

/** Faults latch and force IDLE until cleared. */
void foc_clear_faults(foc_t *f);

/** Run one PWM period. Must be called at 1/cfg.ts. */
void foc_step(foc_t *f, const foc_inputs_t *in, foc_outputs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONTROLLER_H */
