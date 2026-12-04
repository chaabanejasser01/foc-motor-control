/* Closed-loop performance requirements. These are the numbers quoted in the
 * README: if a change degrades them, CI fails. */
#include "foc/foc_math.h"
#include "sim/metrics.h"
#include "sim/profiles.h"
#include "sim/scenario.h"
#include "test_util.h"

static const motor_profile_t *const PROFILES[2] = {&PROFILE_GIMBAL, &PROFILE_DRONE};

static void run(scenario_id_t id, const motor_profile_t *p, float enc_dir, trace_t *tr,
                scenario_result_t *r)
{
    scenario_opts_t o = scenario_default_opts();
    o.enc_dir = enc_dir;
    trace_init(tr);
    const int rc = scenario_run(id, p, &o, tr, r);
    CHECK(rc == 0);
    CHECK(r->faults == 0u);
    CHECK_LT(r->max_phase_current, 1.1f * p->i_max);
}

static void test_current_step(void)
{
    for (int k = 0; k < 2; ++k) {
        const motor_profile_t *p = PROFILES[k];
        trace_t tr;
        scenario_result_t r;
        run(SCN_CURRENT, p, 0.0f, &tr, &r);
        step_metrics_t m;
        CHECK(step_metrics(&tr, trace_get_iq, 0.005f, 0.025f, 0.0f, p->demo_iq, &m) == 0);
        CHECK_LT(m.rise_time, 300e-6f);
        CHECK_LT(m.overshoot_pct, 10.0f);
        CHECK_LT(m.settling_time, 1e-3f);
        CHECK_LT(fabsf(m.ss_error), 0.02f * p->demo_iq);
        /* field-oriented: d-axis current stays near zero */
        CHECK_LT(trace_max_abs(&tr, trace_get_id, 0.0f, 1.0f), 0.05f * p->demo_iq);
        trace_free(&tr);
    }
}

static void test_velocity(void)
{
    for (int k = 0; k < 2; ++k) {
        const motor_profile_t *p = PROFILES[k];
        trace_t tr;
        scenario_result_t r;
        run(SCN_VELOCITY, p, 0.0f, &tr, &r);
        step_metrics_t m;
        CHECK(step_metrics(&tr, trace_get_vel, 0.1f, 0.5f, 0.0f, p->demo_vel, &m) == 0);
        CHECK_LT(m.overshoot_pct, 10.0f);
        CHECK_LT(fabsf(m.ss_error), 0.01f * p->demo_vel);
        /* load step: speed recovers to within 1 % before the load is removed */
        CHECK(step_metrics(&tr, trace_get_vel, 0.5f, 0.8f, p->demo_vel, p->demo_vel, &m) == 0);
        CHECK_LT(fabsf(m.ss_error), 0.01f * p->demo_vel);
        /* reversal reaches the negative setpoint */
        CHECK(step_metrics(&tr, trace_get_vel, 1.0f, 1.6f, p->demo_vel, -p->demo_vel, &m) == 0);
        CHECK_LT(fabsf(m.ss_error), 0.01f * p->demo_vel);
        /* PLL speed estimate stays close to the true speed */
        CHECK_LT(trace_max_abs(&tr, trace_get_vel_err_est, 0.3f, 0.5f), 0.02f * p->demo_vel);
        trace_free(&tr);
    }
}

static void test_position(void)
{
    const float deg = FOC_PI / 180.0f;
    for (int k = 0; k < 2; ++k) {
        const motor_profile_t *p = PROFILES[k];
        trace_t tr;
        scenario_result_t r;
        run(SCN_POSITION, p, 0.0f, &tr, &r);
        step_metrics_t m;
        CHECK(step_metrics(&tr, trace_get_pos, 0.1f, 0.6f, 0.0f, 0.5f * FOC_PI, &m) == 0);
        CHECK_LT(m.overshoot_pct, 5.0f);
        CHECK_LT(fabsf(m.ss_error), 0.1f * deg);
        CHECK(step_metrics(&tr, trace_get_pos, 1.1f, 1.9f, -FOC_PI, 4.0f * FOC_PI, &m) == 0);
        CHECK_LT(m.settling_time, 0.4f);
        CHECK_LT(fabsf(m.ss_error), 0.1f * deg);
        /* stiffness: a load-torque step moves the shaft by less than 3 deg,
         * and integral action brings it back */
        CHECK_LT(trace_max_abs(&tr, trace_get_pos_err, 1.9f, 2.2f), 3.0f * deg);
        CHECK_LT(trace_max_abs(&tr, trace_get_pos_err, 2.15f, 2.2f), 0.5f * deg);
        trace_free(&tr);
    }
}

/* The whole pipeline must also work with the encoder mounted the other way. */
static void test_reversed_encoder(void)
{
    trace_t tr;
    scenario_result_t r;
    run(SCN_POSITION, &PROFILE_GIMBAL, -1.0f, &tr, &r);
    step_metrics_t m;
    CHECK(step_metrics(&tr, trace_get_pos, 1.1f, 1.9f, -FOC_PI, 4.0f * FOC_PI, &m) == 0);
    CHECK_LT(fabsf(m.ss_error), 0.002f);
    trace_free(&tr);
}

int main(void)
{
    RUN(test_current_step);
    RUN(test_velocity);
    RUN(test_position);
    RUN(test_reversed_encoder);
    TEST_MAIN_END();
}
