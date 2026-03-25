#include "dynamics.h"
#include <math.h>

// atomospheric model
float atmosphere_density(float h) {

    // improve from notes using proper lapse rate sea level info

    // US standard atmosphere exponential approximation
    // accurate enough below 10km
    if (h < 0.0f) h = 0.0f;
    return RHO_0 * expf(-h / H_SCALE);
}

// drag coefficient look up placeholder for now
float cd_lookup(float h, float v, float u_act) {
    // suppress unused parameter warnings until CFD table is wired in
    (void)h;
    (void)v;
    // linear interpolation between retracted and deployed C_D
    // clamp u_act to [0,1]
    float u = u_act < 0.0f ? 0.0f : (u_act > 1.0f ? 1.0f : u_act);
    return CD_BASE + u * CD_DELTA;
}

float drag_force(float h, float v, float u_act) {
    float rho  = atmosphere_density(h);
    float cd   = cd_lookup(h, v, u_act);
    // F = 0.5 * rho * v^2 * Cd * A
    // v^2 always positive, drag always opposes motion
    return 0.5f * rho * v * v * cd * ROCKET_AREA;
}

// EOM
void dynamics_f(const float x[STATE_SIZE],
                float u_cmd,
                float xdot[STATE_SIZE]) {

    float h     = x[STATE_H];
    float v     = x[STATE_V];
    float theta = x[STATE_THETA];
    float u_act = x[STATE_U_ACT];

    float cos_theta = cosf(theta);

    // dh/dt = v * cos(theta)
    xdot[STATE_H] = v * cos_theta;

    // dv/dt = -g*cos(theta) - F_drag/m
    float fd = drag_force(h, v, u_act);
    xdot[STATE_V] = -(G * cos_theta) - (fd / ROCKET_MASS);

    // dtheta/dt = 0 — held constant, updated each timestep from IMU
    xdot[STATE_THETA] = 0.0f;

    // du_act/dt = (u_cmd - u_act) / tau  — first order servo lag
    xdot[STATE_U_ACT] = (u_cmd - u_act) / SERVO_TAU;
}

// RK4 Integrator
void dynamics_rk4(const float x[STATE_SIZE],
                  float u_cmd,
                  float dt,
                  float x_out[STATE_SIZE]) {

    float k1[STATE_SIZE], k2[STATE_SIZE];
    float k3[STATE_SIZE], k4[STATE_SIZE];
    float x_tmp[STATE_SIZE];
    int i;

    // k1 = f(x)
    dynamics_f(x, u_cmd, k1);

    // k2 = f(x + dt/2 * k1)
    for (i = 0; i < STATE_SIZE; i++)
        x_tmp[i] = x[i] + 0.5f * dt * k1[i];
    dynamics_f(x_tmp, u_cmd, k2);

    // k3 = f(x + dt/2 * k2)
    for (i = 0; i < STATE_SIZE; i++)
        x_tmp[i] = x[i] + 0.5f * dt * k2[i];
    dynamics_f(x_tmp, u_cmd, k3);

    // k4 = f(x + dt * k3)
    for (i = 0; i < STATE_SIZE; i++)
        x_tmp[i] = x[i] + dt * k3[i];
    dynamics_f(x_tmp, u_cmd, k4);

    // x_out = x + dt/6 * (k1 + 2k2 + 2k3 + k4)
    for (i = 0; i < STATE_SIZE; i++)
        x_out[i] = x[i] + (dt / 6.0f) * (k1[i]
                                         + 2.0f * k2[i]
                                         + 2.0f * k3[i]
                                         + k4[i]);

    // hard floor — rocket can't go below ground
    if (x_out[STATE_H] < 0.0f) x_out[STATE_H] = 0.0f;

    // clamp u_act to [0, 1]
    if (x_out[STATE_U_ACT] < 0.0f) x_out[STATE_U_ACT] = 0.0f;
    if (x_out[STATE_U_ACT] > 1.0f) x_out[STATE_U_ACT] = 1.0f;
}

// apogee predictor — coast simulation with u=0
// used each timestep to estimate time to apogee → sets horizon N
float predict_apogee(const float x[STATE_SIZE], float dt_coarse) {
    float x_sim[STATE_SIZE];
    int i;

    for (i = 0; i < STATE_SIZE; i++)
        x_sim[i] = x[i];

    // integrate forward with brakes retracted until v <= 0
    // cap at 2000 iterations (safety — 2000 * 0.1s = 200s max)
    for (i = 0; i < 2000; i++) {
        if (x_sim[STATE_V] <= 0.0f) break;
        dynamics_rk4(x_sim, 0.0f, dt_coarse, x_sim);
    }

    return x_sim[STATE_H];
}