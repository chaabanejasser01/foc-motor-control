/**
 * @file foc_hal.h
 * @brief Interface a hardware port must implement (STM32, simulator, ...).
 *
 * The control core (firmware/core) is hardware-independent. A port provides
 * these functions and calls foc_step() / foc_calib_step() from its PWM-
 * synchronous interrupt:
 *
 *   void ADC_IRQHandler(void)          // fires once per PWM period
 *   {
 *       foc_inputs_t in;
 *       foc_outputs_t out;
 *       foc_hal_read_inputs(&in);      // currents sampled at PWM centre
 *       foc_step(&foc, &in, &out);
 *       foc_hal_write_outputs(&out);   // takes effect next PWM period
 *   }
 *
 * The simulator in sim/ plays the role of this layer on a PC.
 */
#ifndef FOC_HAL_H
#define FOC_HAL_H

#include "foc/foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Configure PWM timer, ADC trigger, encoder interface. Outputs start disabled. */
void foc_hal_init(float pwm_freq_hz);

/** Read phase currents [A], bus voltage [V] and encoder angle [rad]. */
void foc_hal_read_inputs(foc_inputs_t *in);

/** Load duty cycles (applied from the next period) and set the gate enable. */
void foc_hal_write_outputs(const foc_outputs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_HAL_H */
