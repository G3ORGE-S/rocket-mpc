#ifndef DYNAMICS_H
#define DYNAMICS_H

// rocket physical parameters — update these with real values
#define ROCKET_MASS          2.0f        // kg, dry mass at burnout
#define ROCKET_DIAMETER      0.085f      // m
#define ROCKET_AREA          (3.14159f * (ROCKET_DIAMETER/2.0f) * (ROCKET_DIAMETER/2.0f))

// atmosphere
#define RHO_0                1.225f      // kg/m^3, sea level density
#define H_SCALE              8500.0f     // m, atmosphere scale height
#define G                    9.81f       // m/s^2

// servo lag time constant (MG995)
#define SERVO_TAU            0.15f       // s

// state vector indices — x[0..3]
#define STATE_H              0           // altitude m
#define STATE_V              1           // speed along flight path m/s
#define STATE_THETA          2           // off-vertical angle rad
#define STATE_U_ACT          3           // actual brake deployment 0-1
#define STATE_SIZE           4

// input: commanded brake deployment
// u_cmd in [0, 1]

// C_D placeholder — will be replaced by CFD table
// for now: simple model C_D = C_D0 + u_act * delta_CD
#define CD_BASE              0.45f       // base drag coefficient (brakes retracted)
#define CD_DELTA             0.80f       // additional drag at full deployment

typedef struct {
    float h;        // altitude m
    float v;        // speed along flight path m/s
    float theta;    // off-vertical angle rad
    float u_act;    // actual brake deployment 0-1
} RocketState;

// evaluate air density at altitude h
float atmosphere_density(float h);

// evaluate drag coefficient — placeholder until CFD table ready
float cd_lookup(float h, float v, float u_act);

// evaluate drag force
float drag_force(float h, float v, float u_act);

// compute state derivatives: xdot = f(x, u_cmd)
// x:     current state [h, v, theta, u_act]
// u_cmd: commanded brake deployment [0, 1]
// xdot:  output derivatives [hdot, vdot, thetadot, u_act_dot]
void dynamics_f(const float x[STATE_SIZE],float u_cmd,float xdot[STATE_SIZE]);

// integrate one step using RK4
// x_out: state after dt seconds
void dynamics_rk4(const float x[STATE_SIZE],float u_cmd,float dt,float x_out[STATE_SIZE]);

// simple coast simulation with u=0, returns predicted apogee altitude
// used by NMPC to estimate horizon length N at each timestep
float predict_apogee(const float x[STATE_SIZE], float dt_coarse);

#endif // DYNAMICS_H