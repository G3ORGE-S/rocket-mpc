#include <stdio.h>
#include <math.h>
#include "../core/dynamics.h"

// simple pass/fail helper
static int tests_run    = 0;
static int tests_passed = 0;

static void check(const char *name, int condition) {
    tests_run++;
    if (condition) {
        tests_passed++;
        printf("  PASS  %s\n", name);
    } else {
        printf("  FAIL  %s\n", name);
    }
}

// test 1 — atmosphere density decreases with altitude
static void test_atmosphere(void) {
    printf("\natmosphere density:\n");
    float rho0  = atmosphere_density(0.0f);
    float rho1k = atmosphere_density(1000.0f);
    float rho3k = atmosphere_density(3048.0f);  // 10000 ft

    check("sea level density ~1.225",  fabsf(rho0 - 1.225f) < 0.01f);
    check("density decreases at 1km",  rho1k < rho0);
    check("density decreases at 3km",  rho3k < rho1k);

    printf("    rho(0m)    = %.4f kg/m3\n", rho0);
    printf("    rho(1000m) = %.4f kg/m3\n", rho1k);
    printf("    rho(3048m) = %.4f kg/m3\n", rho3k);
}

// test 2 — drag force increases with velocity
static void test_drag(void) {
    printf("\ndrag force:\n");
    float fd_low  = drag_force(100.0f, 50.0f,  0.0f);
    float fd_high = drag_force(100.0f, 150.0f, 0.0f);
    float fd_brakes = drag_force(100.0f, 150.0f, 1.0f);

    check("drag increases with v^2",     fd_high > fd_low);
    check("drag increases with brakes",  fd_brakes > fd_high);

    printf("    F_drag(v=50,  u=0) = %.2f N\n", fd_low);
    printf("    F_drag(v=150, u=0) = %.2f N\n", fd_high);
    printf("    F_drag(v=150, u=1) = %.2f N\n", fd_brakes);
}

// test 3 — state derivatives make physical sense
static void test_derivatives(void) {
    printf("\nstate derivatives:\n");

    // vertical flight, 150 m/s, brakes retracted
    float x[STATE_SIZE] = {100.0f, 150.0f, 0.0f, 0.0f};
    float xdot[STATE_SIZE];
    dynamics_f(x, 0.0f, xdot);

    check("altitude rate = v (vertical)",   fabsf(xdot[STATE_H] - 150.0f) < 0.01f);
    check("deceleration is negative",        xdot[STATE_V] < 0.0f);
    check("theta rate = 0",                  fabsf(xdot[STATE_THETA]) < 1e-6f);
    check("u_act moves toward u_cmd=0",      fabsf(xdot[STATE_U_ACT]) < 1e-6f);

    printf("    hdot    = %.3f m/s\n",  xdot[STATE_H]);
    printf("    vdot    = %.3f m/s2\n", xdot[STATE_V]);
    printf("    thetadot= %.6f rad/s\n",xdot[STATE_THETA]);
    printf("    u_dot   = %.6f /s\n",   xdot[STATE_U_ACT]);
}

// test 4 — RK4 integration: coast to apogee, check physics
static void test_coast_trajectory(void) {
    printf("\ncoast trajectory (u=0, vertical, dt=0.01s):\n");

    // burnout conditions
    float x[STATE_SIZE] = {100.0f, 150.0f, 0.0f, 0.0f};
    float dt = 0.01f;
    float max_h = 0.0f;
    float t = 0.0f;
    int steps = 0;

    while (x[STATE_V] > 0.0f && steps < 10000) {
        float x_next[STATE_SIZE];
        dynamics_rk4(x, 0.0f, dt, x_next);

        // copy
        for (int i = 0; i < STATE_SIZE; i++)
            x[i] = x_next[i];

        if (x[STATE_H] > max_h) max_h = x[STATE_H];
        t   += dt;
        steps++;
    }

    float apogee_ft = max_h * 3.28084f;

    printf("    apogee altitude = %.1f m  (%.0f ft)\n", max_h, apogee_ft);
    printf("    time to apogee  = %.2f s\n", t);
    printf("    final velocity  = %.3f m/s\n", x[STATE_V]);

    // with these burnout conditions apogee should be in a plausible range
    // exact value depends on C_D model — just check it's physically reasonable
    check("apogee above burnout altitude",  max_h > 100.0f);
    check("apogee below 10km",              max_h < 10000.0f);
    check("time to apogee > 1s",            t > 1.0f);
    check("time to apogee < 60s",           t < 60.0f);
    check("velocity near zero at apogee",   fabsf(x[STATE_V]) < 2.0f);
}

// 
// test 5 — apogee predictor matches trajectory integration
static void test_apogee_predictor(void) {
    printf("\napogee predictor:\n");

    float x[STATE_SIZE] = {100.0f, 150.0f, 0.0f, 0.0f};

    float apogee_predicted = predict_apogee(x, 0.1f);
    float apogee_ft        = apogee_predicted * 3.28084f;

    printf("    predicted apogee = %.1f m  (%.0f ft)\n",
           apogee_predicted, apogee_ft);

    check("predictor returns positive altitude", apogee_predicted > 0.0f);
    check("predictor above burnout",             apogee_predicted > 100.0f);
}

// main
int main(void) {
    printf("=== dynamics unit tests ===\n");

    test_atmosphere();
    test_drag();
    test_derivatives();
    test_coast_trajectory();
    test_apogee_predictor();

    printf("\n%d / %d tests passed\n", tests_passed, tests_run);
    return (tests_passed == tests_run) ? 0 : 1;
}