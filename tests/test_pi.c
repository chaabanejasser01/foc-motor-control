#include "foc/foc_pi.h"
#include "test_util.h"

/* With a constant error and no saturation, the output is kp*e + ki*e*t. */
static void test_linear(void)
{
    foc_pi_t pi;
    foc_pi_init(&pi, 2.0f, 10.0f, 1e-3f);
    float y = 0.0f;
    for (int k = 0; k < 100; ++k) {
        y = foc_pi_step(&pi, 0.5f, 0.0f, -100.0f, 100.0f);
    }
    /* after 100 steps the integrator holds 99 increments when y is computed */
    CHECK_NEAR(y, 2.0f * 0.5f + 10.0f * 0.5f * 99e-3f, 1e-4);
}

static void test_feedforward_and_limits(void)
{
    foc_pi_t pi;
    foc_pi_init(&pi, 1.0f, 0.0f, 1e-3f);
    CHECK_NEAR(foc_pi_step(&pi, 0.0f, 3.0f, -5.0f, 5.0f), 3.0f, 1e-6);
    CHECK_NEAR(foc_pi_step(&pi, 10.0f, 0.0f, -5.0f, 5.0f), 5.0f, 1e-6);
    CHECK_NEAR(foc_pi_step(&pi, -10.0f, 0.0f, -5.0f, 5.0f), -5.0f, 1e-6);
}

/* Anti-windup: after a long saturation, the output must leave the limit as
 * soon as the error changes sign, instead of waiting for the integrator to
 * unwind. */
static void test_anti_windup(void)
{
    foc_pi_t pi;
    foc_pi_init(&pi, 0.1f, 100.0f, 1e-3f);
    for (int k = 0; k < 10000; ++k) {
        (void)foc_pi_step(&pi, 50.0f, 0.0f, -1.0f, 1.0f);
    }
    CHECK(pi.integ <= 1.0f);
    float y = 1.0f;
    int steps = 0;
    while (y >= 1.0f && steps < 1000) {
        y = foc_pi_step(&pi, -1.0f, 0.0f, -1.0f, 1.0f);
        ++steps;
    }
    CHECK_LT(steps, 3);
}

int main(void)
{
    RUN(test_linear);
    RUN(test_feedforward_and_limits);
    RUN(test_anti_windup);
    TEST_MAIN_END();
}
