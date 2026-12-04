#include <string.h>

#include "foc/foc_controller.h"
#include "foc/foc_math.h"
#include "test_util.h"

static foc_config_t base_config(void)
{
    foc_config_t c;
    memset(&c, 0, sizeof c);
    c.ts = 50e-6f;
    c.outer_div = 10;
    c.pole_pairs = 7;
    c.enc_dir = 1.0f;
    c.cur_kp = 6.0f;
    c.cur_ki = 30000.0f;
    c.i_max = 1.0f;
    c.v_margin = 0.95f;
    c.vel_kp = 0.1f;
    c.vel_ki = 5.0f;
    c.vel_max = 100.0f;
    c.acc_max = 1000.0f;
    c.pos_kp = 40.0f;
    c.pll_bw = 900.0f;
    c.i_trip = 2.0f;
    c.vbus_min = 6.0f;
    c.vbus_max = 18.0f;
    c.vel_trip = 150.0f;
    return c;
}

static foc_inputs_t inputs(float ia, float ib, float ic, float vbus, float th)
{
    foc_inputs_t in;
    in.i_abc[0] = ia;
    in.i_abc[1] = ib;
    in.i_abc[2] = ic;
    in.vbus = vbus;
    in.theta_enc = th;
    return in;
}

static void test_idle_disables_outputs(void)
{
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    const foc_inputs_t in = inputs(0, 0, 0, 12.0f, 0.0f);
    foc_step(&f, &in, &out);
    CHECK(!out.enable);
    CHECK(f.mode == FOC_MODE_IDLE);
}

static void test_overcurrent_trips_and_latches(void)
{
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    foc_set_mode(&f, FOC_MODE_CURRENT);
    foc_set_current(&f, 0.5f);

    foc_inputs_t in = inputs(0, 0, 0, 12.0f, 0.0f);
    foc_step(&f, &in, &out);
    CHECK(out.enable);

    in = inputs(2.5f, -1.25f, -1.25f, 12.0f, 0.0f); /* above 2 A trip */
    foc_step(&f, &in, &out);
    CHECK(!out.enable);
    CHECK(f.faults & FOC_FAULT_OVERCURRENT);
    CHECK(f.mode == FOC_MODE_IDLE);

    /* cannot re-enable while the fault is latched */
    foc_set_mode(&f, FOC_MODE_CURRENT);
    CHECK(f.mode == FOC_MODE_IDLE);
    foc_clear_faults(&f);
    foc_set_mode(&f, FOC_MODE_CURRENT);
    CHECK(f.mode == FOC_MODE_CURRENT);
}

static void test_bus_voltage_faults(void)
{
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_outputs_t out;

    foc_init(&f, &cfg);
    foc_set_mode(&f, FOC_MODE_CURRENT);
    foc_inputs_t in = inputs(0, 0, 0, 25.0f, 0.0f);
    foc_step(&f, &in, &out);
    CHECK(f.faults & FOC_FAULT_OVERVOLTAGE);
    CHECK(!out.enable);

    foc_init(&f, &cfg);
    foc_set_mode(&f, FOC_MODE_CURRENT);
    in = inputs(0, 0, 0, 3.0f, 0.0f);
    foc_step(&f, &in, &out);
    CHECK(f.faults & FOC_FAULT_UNDERVOLTAGE);
}

/* Currents aligned with the q axis at a given encoder angle must read as iq. */
static void test_measured_dq(void)
{
    foc_config_t cfg = base_config();
    cfg.enc_offset_e = 0.4f;
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    const float th_enc = 1.1f;
    const float th_e = 7.0f * th_enc - 0.4f;
    const float iq = 0.8f;
    /* q axis leads d by 90 deg: phase current peak at th_e + pi/2 */
    const float a = th_e + 0.5f * FOC_PI;
    const foc_inputs_t in = inputs(iq * cosf(a), iq * cosf(a - FOC_2PI / 3.0f),
                                   iq * cosf(a + FOC_2PI / 3.0f), 12.0f, th_enc);
    foc_step(&f, &in, &out);
    CHECK_NEAR(f.tlm.iq, iq, 1e-4);
    CHECK_NEAR(f.tlm.id, 0.0f, 1e-4);
}

/* Entering position mode must hold the present position (no jump). */
static void test_position_mode_holds(void)
{
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    const foc_inputs_t in = inputs(0, 0, 0, 12.0f, 2.0f);
    for (int k = 0; k < 50; ++k) {
        foc_step(&f, &in, &out);
    }
    foc_set_mode(&f, FOC_MODE_POSITION);
    CHECK_NEAR(foc_position_error(&f), 0.0f, 1e-6);
    CHECK_NEAR(foc_get_position(&f), 2.0f, 1e-3);
    foc_step(&f, &in, &out);
    CHECK_NEAR(f.iq_cmd, 0.0f, 1e-3);
}

/* The PLL velocity must converge to a constant encoder speed, including
 * across the 2*pi wrap of the encoder. */
static void test_pll_tracks_speed(void)
{
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    const float w = 37.0f;
    for (int k = 0; k < 4000; ++k) {
        const float th = foc_wrap_2pi(w * cfg.ts * (float)k);
        const foc_inputs_t in = inputs(0, 0, 0, 12.0f, th);
        foc_step(&f, &in, &out);
    }
    CHECK_NEAR(f.pll_vel, w, 0.05);
    CHECK_NEAR(foc_get_position(&f), w * cfg.ts * 3999.0f, 1e-3);
}

/* Regression test: after many turns the velocity estimate must be as good
 * as at the start. A single-float multi-turn position loses resolution as it
 * grows; the previous estimator was biased by 0.05 rad/s after ~950 turns
 * and showed speed ripple in the simulation. */
static void test_pll_precision_after_many_turns(void)
{
    enum { N = 400000, WIN = 2000 }; /* 20 s at 20 kHz -> about 950 turns */
    const foc_config_t cfg = base_config();
    foc_t f;
    foc_init(&f, &cfg);
    foc_outputs_t out;
    const double w = 300.0; /* rad/s */
    static double vel[WIN];
    for (int k = 0; k < N; ++k) {
        const double th = fmod(w * (double)cfg.ts * (double)k, 6.283185307179586);
        const foc_inputs_t in = inputs(0, 0, 0, 12.0f, (float)th);
        foc_step(&f, &in, &out);
        if (k >= N - WIN) {
            vel[k - (N - WIN)] = (double)f.pll_vel;
        }
    }
    double mean = 0.0;
    for (int k = 0; k < WIN; ++k) {
        mean += vel[k] / WIN;
    }
    double var = 0.0;
    for (int k = 0; k < WIN; ++k) {
        var += (vel[k] - mean) * (vel[k] - mean) / WIN;
    }
    CHECK_NEAR(mean, w, 0.01);
    CHECK_LT(sqrt(var), 0.01);
    const int n = N;
    /* and the multi-turn position still adds up */
    CHECK_NEAR(foc_get_position(&f), (float)(w * (double)cfg.ts * (double)(n - 1)), 0.05);
}

int main(void)
{
    RUN(test_idle_disables_outputs);
    RUN(test_overcurrent_trips_and_latches);
    RUN(test_bus_voltage_faults);
    RUN(test_measured_dq);
    RUN(test_position_mode_holds);
    RUN(test_pll_tracks_speed);
    RUN(test_pll_precision_after_many_turns);
    TEST_MAIN_END();
}
