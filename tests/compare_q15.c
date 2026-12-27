/* Compares the float and Q15 controllers on the PC, with the servo motor in the loop. */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "control.h"
#include "control_q15.h"

#define DEG   (3.14159265358979 / 180.0)
#define LIMIT (0.005 * 12.0) /* SRV-006: 0.5% of the voltage limit */

typedef struct {
    double i, w, theta;
} motor_t;

/* 1 ms of the motor in matlab/servo_params.m. */
static void motor_step(motor_t *m, double v, double load)
{
    const double R = 2.0, L = 0.5e-3, K = 0.02, b = 2e-6, N = 100.0, J = 2.2e-6;
    const int substeps = 1000;
    const double dt = 1e-3 / substeps;

    for (int n = 0; n < substeps; n++) {
        double di = (v - R * m->i - K * m->w) / L;
        double dw = (K * m->i - b * m->w - load / N) / J;
        m->theta += m->w / N * dt;
        m->i += di * dt;
        m->w += dw * dt;
    }
}

typedef enum { STEP_LOAD, JAM, SINE, NOISE } scenario_t;

static double noise(void)
{
    return (2.0 * rand() / RAND_MAX - 1.0) * 0.1 * DEG;
}

/*
 * Runs one scenario and returns the largest voltage difference. The motor follows
 * the float or the Q15 controller; both get the same input sequence.
 *
 * With exact_inputs the float controller gets the full-resolution angles. A constant
 * rounding error of the reference (up to half an LSB) then adds up in only one of
 * the integrals, so the difference grows with the length of the run. In a closed
 * loop this is only a 0.002 deg offset. Without exact_inputs both controllers get
 * the rounded angles and only the arithmetic is compared.
 */
static double run(scenario_t s, int steps, bool q15_drives, bool exact_inputs, double *angle)
{
    motor_t m = {0};
    control_t cf = {0};
    control_q15_t cq = {0};
    double worst = 0.0;

    srand(1);
    for (int k = 0; k < steps; k++) {
        double t = k * 1e-3;
        double ref = 10.0 * DEG * ((s == STEP_LOAD) ? (k >= 10) : 1.0);
        if (s == SINE) {
            ref *= sin(2.0 * 3.14159265358979 * 2.0 * t);
        }
        double seen = m.theta + ((s == NOISE) ? noise() : 0.0);

        int16_t ref_q = q15_from_angle((float)ref);
        int16_t seen_q = q15_from_angle((float)seen);
        const float lsb = Q15_ANGLE_FULL_SCALE / 32768.0F;

        float uf = exact_inputs ? control_step(&cf, (float)ref, (float)seen)
                                : control_step(&cf, (float)ref_q * lsb, (float)seen_q * lsb);
        float uq = q15_to_volts(control_q15_step(&cq, ref_q, seen_q));
        worst = fmax(worst, fabs((double)uf - (double)uq));
        if (angle != NULL) {
            angle[k] = m.theta / DEG;
        }
        motor_step(&m, q15_drives ? (double)uq : (double)uf,
                   (s != JAM && k >= 250) ? 0.5 : 0.0);
        if (s == JAM && k < 1000) {
            m.w = 0.0;
            m.theta = 0.0;
        }
    }
    return worst;
}

int main(void)
{
    static const struct {
        const char *name;
        scenario_t s;
        int steps;
    } cases[] = {
        {"10 deg step, load", STEP_LOAD, 500},
        {"jammed for 1 s", JAM, 3000},
        {"2 Hz sine, load", SINE, 10000},
        {"0.1 deg noise, load", NOISE, 10000},
    };
    bool ok = true;

    printf("Largest voltage difference (limit %.0f mV)  arithmetic only  with input rounding\n",
           1e3 * LIMIT);
    for (size_t n = 0; n < sizeof cases / sizeof cases[0]; n++) {
        double d = run(cases[n].s, cases[n].steps, false, false, NULL);
        double d_exact = run(cases[n].s, cases[n].steps, false, true, NULL);
        ok = ok && d <= LIMIT;
        printf("  %-20s %6d steps %12.2f mV %15.1f mV\n", cases[n].name, cases[n].steps,
               1e3 * d, 1e3 * d_exact);
    }

    printf("Each controller in its own loop:\n");
    for (int q = 0; q < 2; q++) {
        double a[500];
        double peak = 0.0;
        int last_outside = 0;

        (void)run(STEP_LOAD, 500, q == 1, true, a);
        for (int k = 10; k < 250; k++) {
            peak = fmax(peak, a[k]);
            if (fabs(a[k] - 10.0) > 0.2) {
                last_outside = k;
            }
        }
        double overshoot = 10.0 * (peak - 10.0);
        double error = 10.0 - a[499];
        int settling = last_outside + 1 - 10;
        ok = ok && overshoot <= 5.0 && settling <= 200 && fabs(error) <= 0.1;
        printf("  %-5s overshoot %.2f%%, settling %d ms, error under load %.3f deg\n",
               (q == 1) ? "Q15" : "float", overshoot, settling, error);
    }
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
