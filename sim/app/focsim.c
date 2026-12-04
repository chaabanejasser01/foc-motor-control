/**
 * focsim - run the FOC firmware against a simulated motor.
 *
 *   focsim [--motor gimbal|drone] [--scenario NAME|all] [--outdir DIR] [--seed N]
 *
 * Scenarios: calibration, current, velocity, position, all.
 * Writes DIR/<motor>_<scenario>.csv and prints a summary of the results.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "foc/foc_math.h"
#include "sim/metrics.h"
#include "sim/profiles.h"
#include "sim/scenario.h"

static void usage(void)
{
    fprintf(stderr, "usage: focsim [--motor gimbal|drone] [--scenario "
                    "calibration|current|velocity|position|all] [--outdir DIR] [--seed N]\n");
}

/* Largest drop of the speed below `target` within [t0, t1). */
static float min_speed_dip(const trace_t *tr, float target, float t0, float t1)
{
    float dip = 0.0f;
    for (size_t k = 0; k < tr->n; ++k) {
        const trace_row_t *r = &tr->rows[k];
        if (r->t >= t0 && r->t < t1 && target - r->vel > dip) {
            dip = target - r->vel;
        }
    }
    return dip;
}

static void print_summary(scenario_id_t id, const motor_profile_t *p, const trace_t *tr,
                          const scenario_result_t *r)
{
    printf("== %s / %s ==\n", p->name, scenario_name(id));
    if (r->cal_state != FOC_CAL_DONE) {
        printf("  calibration FAILED: %s\n", foc_calib_error_str(r->cal_error));
        return;
    }
    if (id == SCN_CALIBRATION) {
        const float r_err = 100.0f * (r->cal.r_phase / p->motor.rs - 1.0f);
        const float l_err = 100.0f * (r->cal.l_phase / p->motor.ld - 1.0f);
        printf("  resistance   %.4f ohm   (true %.4f, error %+.2f %%)\n", (double)r->cal.r_phase,
               (double)p->motor.rs, (double)r_err);
        printf("  inductance   %.2f uH    (true %.2f, error %+.2f %%)\n",
               (double)(r->cal.l_phase * 1e6f), (double)(p->motor.ld * 1e6f), (double)l_err);
        printf("  pole pairs   %d          (true %d)\n", r->cal.pole_pairs, p->motor.pole_pairs);
        printf("  encoder dir  %+.0f\n", (double)r->cal.enc_dir);
        printf("  enc. offset  %.4f rad e (error %+.2f deg electrical)\n",
               (double)r->cal.enc_offset_e, (double)(r->offset_error_e * 180.0f / FOC_PI));
        printf("  ADC offsets  %+.4f %+.4f %+.4f A (true %+.4f %+.4f %+.4f)\n",
               (double)r->cal.i_offset[0], (double)r->cal.i_offset[1], (double)r->cal.i_offset[2],
               (double)p->sensors.i_offset[0], (double)p->sensors.i_offset[1],
               (double)p->sensors.i_offset[2]);
        return;
    }

    step_metrics_t m;
    switch (id) {
    case SCN_CURRENT:
        step_metrics(tr, trace_get_iq, 0.005f, 0.025f, 0.0f, p->demo_iq, &m);
        printf("  iq step 0 -> %.2f A: rise %.0f us, overshoot %.1f %%, settle %.0f us\n",
               (double)p->demo_iq, (double)(m.rise_time * 1e6f), (double)m.overshoot_pct,
               (double)(m.settling_time * 1e6f));
        printf("  max |id| (cross-coupling) %.3f A\n",
               (double)trace_max_abs(tr, trace_get_id, 0.0f, 1.0f));
        break;
    case SCN_VELOCITY:
        step_metrics(tr, trace_get_vel, 0.1f, 0.5f, 0.0f, p->demo_vel, &m);
        printf("  speed step 0 -> %.0f rad/s: rise %.1f ms, overshoot %.1f %%, error %.3f rad/s\n",
               (double)p->demo_vel, (double)(m.rise_time * 1e3f), (double)m.overshoot_pct,
               (double)m.ss_error);
        step_metrics(tr, trace_get_vel, 0.5f, 0.8f, p->demo_vel, p->demo_vel, &m);
        printf("  load step %.3f Nm: max speed dip %.2f rad/s, error after %.3f rad/s\n",
               (double)p->demo_load, (double)min_speed_dip(tr, p->demo_vel, 0.5f, 0.8f),
               (double)m.ss_error);
        break;
    case SCN_POSITION:
        step_metrics(tr, trace_get_pos, 0.1f, 0.6f, 0.0f, 0.5f * FOC_PI, &m);
        printf("  move 0 -> 90 deg: rise %.1f ms, overshoot %.2f %%, final error %.3f deg\n",
               (double)(m.rise_time * 1e3f), (double)m.overshoot_pct,
               (double)(m.ss_error * 180.0f / FOC_PI));
        step_metrics(tr, trace_get_pos, 1.1f, 1.9f, -FOC_PI, 4.0f * FOC_PI, &m);
        printf("  move -180 -> +720 deg: settle %.1f ms, final error %.3f deg\n",
               (double)(m.settling_time * 1e3f), (double)(m.ss_error * 180.0f / FOC_PI));
        printf("  max error under %.3f Nm load: %.3f deg\n", (double)(0.5f * p->demo_load),
               (double)(trace_max_abs(tr, trace_get_pos_err, 1.9f, 2.5f) * 180.0f / FOC_PI));
        break;
    default:
        break;
    }
    printf("  peak phase current %.2f A, faults 0x%x\n", (double)r->max_phase_current,
           (unsigned)r->faults);
}

int main(int argc, char **argv)
{
    const char *motor = "gimbal";
    const char *scenario = "all";
    const char *outdir = ".";
    scenario_opts_t opts = scenario_default_opts();

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--motor") == 0 && i + 1 < argc) {
            motor = argv[++i];
        } else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            scenario = argv[++i];
        } else if (strcmp(argv[i], "--outdir") == 0 && i + 1 < argc) {
            outdir = argv[++i];
        } else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            opts.seed = (unsigned)strtoul(argv[++i], NULL, 10);
        } else {
            usage();
            return 2;
        }
    }

    const motor_profile_t *p = profile_find(motor);
    if (p == NULL) {
        fprintf(stderr, "unknown motor '%s'\n", motor);
        return 2;
    }

    int ran = 0;
    int status = 0;
    for (int s = 0; s < SCN_COUNT; ++s) {
        const scenario_id_t id = (scenario_id_t)s;
        if (strcmp(scenario, "all") != 0 && strcmp(scenario, scenario_name(id)) != 0) {
            continue;
        }
        ran = 1;
        trace_t tr;
        trace_init(&tr);
        scenario_result_t r;
        const int rc = scenario_run(id, p, &opts, &tr, &r);
        print_summary(id, p, &tr, &r);

        char path[512];
        snprintf(path, sizeof path, "%s/%s_%s.csv", outdir, p->name, scenario_name(id));
        if (trace_write_csv(&tr, path) != 0) {
            fprintf(stderr, "could not write %s\n", path);
            status = 1;
        }
        trace_free(&tr);
        if (rc != 0) {
            status = 1;
        }
    }
    if (!ran) {
        fprintf(stderr, "unknown scenario '%s'\n", scenario);
        return 2;
    }
    return status;
}
