#include "sim/profiles.h"

#include <string.h>

/* Gimbal-class outrunner (e.g. 2804 size, 12N14P): high resistance, low
 * current, smooth at low speed. Suited to small drivers such as the L6230
 * (X-NUCLEO-IHM07M1). Flux from KV ~ 220 rpm/V, 7 pole pairs. */
const motor_profile_t PROFILE_GIMBAL = {
    .name = "gimbal",
    .description = "gimbal-class BLDC, 7 pole pairs, 5 ohm, 12 V",
    .motor =
        {
            .pole_pairs = 7,
            .rs = 5.0f,
            .ld = 1.0e-3f,
            .lq = 1.0e-3f,
            .flux = 3.57e-3f,
            .j = 2.5e-5f, /* rotor + small load disc */
            .b = 1.0e-6f,
            .tc = 1.0e-3f,
            .cog_amp = 1.5e-3f,
            .cog_periods = 84, /* lcm(12 slots, 14 poles) */
        },
    .sensors =
        {
            .vbus = 12.0f,
            .vbus_noise = 0.02f,
            .i_range = 2.5f,
            .adc_bits = 12,
            .i_noise = 0.005f,
            .i_offset = {0.012f, -0.008f, 0.005f},
            .enc_bits = 14, /* AS5047P-class magnetic encoder */
            .enc_dir = 1.0f,
            .enc_offset = 1.234f,
        },
    .ts = 50e-6f, /* 20 kHz PWM */
    .outer_div = 10,
    .substeps = 10,
    .i_max = 1.0f,
    .i_trip = 2.0f,
    .vel_max = 150.0f,
    .acc_max = 1000.0f,
    .cur_bw_hz = 1000.0f,
    .vel_bw_hz = 30.0f,
    .kt_nom = 0.0375f,
    .j_nom = 2.5e-5f,
    .cal =
        {
            .ts = 50e-6f,
            .pole_pairs = 7,
            .i_cal = 0.5f,
            .v_max = 6.0f,
            .v_ind = 2.0f,
            .ki_cal = 200.0f,
            .sweep_turns_e = 4,
            .sweep_speed_e = 25.0f,
        },
    .demo_iq = 0.5f,
    .demo_vel = 100.0f,
    .demo_load = 0.02f,
};

/* Drone-class outrunner (2212 size, ~920 KV): low resistance and inductance,
 * several amps. Needs a bigger driver such as a DRV8302 board. */
const motor_profile_t PROFILE_DRONE = {
    .name = "drone",
    .description = "drone-class BLDC, 7 pole pairs, 0.12 ohm, 920 KV, 12 V",
    .motor =
        {
            .pole_pairs = 7,
            .rs = 0.12f,
            .ld = 40e-6f,
            .lq = 40e-6f,
            .flux = 8.56e-4f,
            .j = 1.5e-5f,
            .b = 5.0e-7f,
            .tc = 2.0e-3f,
            .cog_amp = 5.0e-4f,
            .cog_periods = 84,
        },
    .sensors =
        {
            .vbus = 12.0f,
            .vbus_noise = 0.02f,
            .i_range = 30.0f,
            .adc_bits = 12,
            .i_noise = 0.03f,
            .i_offset = {0.10f, -0.06f, 0.04f},
            .enc_bits = 14,
            .enc_dir = 1.0f,
            .enc_offset = 1.234f,
        },
    .ts = 50e-6f,
    .outer_div = 10,
    .substeps = 10,
    .i_max = 5.0f,
    .i_trip = 10.0f,
    .vel_max = 900.0f,
    .acc_max = 2500.0f,
    .cur_bw_hz = 1000.0f,
    .vel_bw_hz = 30.0f,
    .kt_nom = 9.0e-3f,
    .j_nom = 1.5e-5f,
    .cal =
        {
            .ts = 50e-6f,
            .pole_pairs = 7,
            .i_cal = 2.0f,
            .v_max = 2.0f,
            .v_ind = 0.5f,
            .ki_cal = 200.0f,
            .sweep_turns_e = 4,
            .sweep_speed_e = 25.0f,
        },
    .demo_iq = 3.0f,
    .demo_vel = 600.0f,
    .demo_load = 0.02f,
};

const motor_profile_t *profile_find(const char *name)
{
    if (strcmp(name, PROFILE_GIMBAL.name) == 0) {
        return &PROFILE_GIMBAL;
    }
    if (strcmp(name, PROFILE_DRONE.name) == 0) {
        return &PROFILE_DRONE;
    }
    return NULL;
}
