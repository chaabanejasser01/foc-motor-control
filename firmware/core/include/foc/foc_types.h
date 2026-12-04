/**
 * @file foc_types.h
 * @brief Data exchanged between the control core and the hardware layer.
 *
 * The core never touches registers. Each PWM period the hardware layer (or
 * the simulator) fills a foc_inputs_t from the ADC and encoder, calls the
 * controller, and writes the returned duty cycles to the timer. This is what
 * lets the exact same control code run in the simulator and on the STM32.
 */
#ifndef FOC_TYPES_H
#define FOC_TYPES_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float i_abc[3];  /**< measured phase currents [A] (raw, offsets not removed) */
    float vbus;      /**< measured DC-link voltage [V] */
    float theta_enc; /**< raw encoder angle, mechanical, in [0, 2*pi) [rad] */
} foc_inputs_t;

typedef struct {
    float duty[3]; /**< PWM duty cycles in [0, 1] for phases a, b, c */
    bool enable;   /**< gate-driver enable; false = all phases floating */
} foc_outputs_t;

#ifdef __cplusplus
}
#endif

#endif /* FOC_TYPES_H */
