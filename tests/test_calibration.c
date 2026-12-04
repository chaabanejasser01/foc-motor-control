/* Calibration must identify the simulated motor correctly for both motor
 * classes, both encoder directions, and arbitrary rotor start angles and
 * encoder mounting offsets. */
#include <stdlib.h>

#include "foc/foc_math.h"
#include "sim/profiles.h"
#include "sim/scenario.h"
#include "test_util.h"

static void check_identification(const motor_profile_t *p, float enc_dir, float theta0,
                                 float enc_offset, unsigned seed)
{
    scenario_opts_t o = scenario_default_opts();
    o.enc_dir = enc_dir;
    o.theta0 = theta0;
    o.enc_offset = enc_offset;
    o.seed = seed;
    scenario_result_t r;
    const int rc = scenario_run(SCN_CALIBRATION, p, &o, NULL, &r);
    CHECK(rc == 0);
    CHECK(r.cal_state == FOC_CAL_DONE);
    CHECK_NEAR(r.cal.r_phase, p->motor.rs, 0.02f * p->motor.rs);
    CHECK_NEAR(r.cal.l_phase, p->motor.ld, 0.05f * p->motor.ld);
    CHECK(r.cal.pole_pairs == p->motor.pole_pairs);
    CHECK(r.cal.enc_dir == enc_dir);
    /* within 3 electrical degrees */
    CHECK_LT(fabsf(r.offset_error_e), 3.0f * FOC_PI / 180.0f);
    for (int k = 0; k < 3; ++k) {
        CHECK_NEAR(r.cal.i_offset[k], p->sensors.i_offset[k], 0.01f * p->sensors.i_range);
    }
}

static void test_gimbal_variants(void)
{
    const float dirs[2] = {1.0f, -1.0f};
    for (int d = 0; d < 2; ++d) {
        for (unsigned s = 1; s <= 3; ++s) {
            const float theta0 = 0.9f * (float)s - 1.0f;
            const float off = 2.1f * (float)s;
            check_identification(&PROFILE_GIMBAL, dirs[d], theta0, off, s);
        }
    }
}

static void test_drone_variants(void)
{
    const float dirs[2] = {1.0f, -1.0f};
    for (int d = 0; d < 2; ++d) {
        for (unsigned s = 1; s <= 3; ++s) {
            const float theta0 = -0.7f * (float)s + 0.2f;
            const float off = 1.3f * (float)s + 0.5f;
            check_identification(&PROFILE_DRONE, dirs[d], theta0, off, s + 10u);
        }
    }
}

/* If the user enters the wrong pole-pair count, calibration must refuse to
 * continue rather than run the motor with a wrong electrical angle. */
static void test_pole_pair_mismatch_detected(void)
{
    motor_profile_t p = PROFILE_GIMBAL;
    p.cal.pole_pairs = 6;
    scenario_result_t r;
    const int rc = scenario_run(SCN_CALIBRATION, &p, NULL, NULL, &r);
    CHECK(rc != 0);
    CHECK(r.cal_state == FOC_CAL_ERROR);
    CHECK(r.cal_error == FOC_CAL_ERR_POLE_PAIRS);
}

/* A disconnected phase (modelled as a huge resistance) must be reported. */
static void test_open_phase_detected(void)
{
    motor_profile_t p = PROFILE_GIMBAL;
    p.motor.rs = 5000.0f;
    /* keep L/R in the range the fixed-step integrator handles */
    p.motor.ld = p.motor.lq = 1.0f;
    scenario_result_t r;
    const int rc = scenario_run(SCN_CALIBRATION, &p, NULL, NULL, &r);
    CHECK(rc != 0);
    CHECK(r.cal_state == FOC_CAL_ERROR);
    CHECK(r.cal_error == FOC_CAL_ERR_NO_CURRENT);
}

int main(void)
{
    RUN(test_gimbal_variants);
    RUN(test_drone_variants);
    RUN(test_pole_pair_mismatch_detected);
    RUN(test_open_phase_detected);
    TEST_MAIN_END();
}
