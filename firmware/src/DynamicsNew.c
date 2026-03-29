#include <stdio.h>
#include <math.h>
#include "DynamicsNew.h"

// ---- helpers ----
float ABS(float a) { return (a < 0.0f) ? -a : a; }
float MIN(float a, float b) { return (a < b) ? a : b; }
float MAX(float a, float b) { return (a > b) ? a : b; }

// ---- dynamics ----
float f1(float s1, float s2) {
    return s2;
}

float f2(float s1, float s2, float Ft, float Cd) {
    return (1.0f/m)*(Ft - 0.5f*rho*Cd*A*s2*s2 - m*g);
}

// RK4 
void rk4(float *s1, float *s2, float Ft, float Cd, float dt) {

    float k1_1 = f1(*s1, *s2);
    float k1_2 = f2(*s1, *s2, Ft, Cd);

    float k2_1 = f1(*s1 + 0.5f*dt*k1_1, *s2 + 0.5f*dt*k1_2);
    float k2_2 = f2(*s1 + 0.5f*dt*k1_1, *s2 + 0.5f*dt*k1_2, Ft, Cd);

    float k3_1 = f1(*s1 + 0.5f*dt*k2_1, *s2 + 0.5f*dt*k2_2);
    float k3_2 = f2(*s1 + 0.5f*dt*k2_1, *s2 + 0.5f*dt*k2_2, Ft, Cd);

    float k4_1 = f1(*s1 + dt*k3_1, *s2 + dt*k3_2);
    float k4_2 = f2(*s1 + dt*k3_1, *s2 + dt*k3_2, Ft, Cd);

    *s1 += (dt/6.0f)*(k1_1 + 2*k2_1 + 2*k3_1 + k4_1);
    *s2 += (dt/6.0f)*(k1_2 + 2*k2_2 + 2*k3_2 + k4_2);
}

// Getting Cd as a function of control input
float GetCd(float u) {
    float min_Cd = Cd_unc;
    float max_Cd = 1.5f;

    float Cd = (max_Cd - min_Cd)/70.0f * u + min_Cd;
    Cd = MIN(max_Cd, MAX(min_Cd, Cd));

    return Cd;
}

// this funnction predicts apogee of the rocket given current altitude, velocity, and control input
float PredictApogee(float h, float v, float u) {

  float dt_predict = 0.01f;   // slightly bigger for speed - smaller more accurate - doesnt have to be same as control loop
  float Cd = GetCd(u); // replace with cfd lookup

  while (v > 0.0f) {
    rk4(&h, &v, 0.0f, Cd, dt_predict);
  }

  return h;
}

// this functions finds the control input that minimising the error between predicted apogee and target apogee
// need to update to use either gradient descent or binary search for faster computation time
float OptimiseControlInput(float h, float v, float u_prev) {

  int iterations = 30; 
  float min_objectiveVal = 1e9f;
  float u_opt = u_prev;
  float alpha = 0.5f;

  for (int i = 0; i < iterations; i++) {

    float u = (u_max - u_min)/((float)iterations - 1.0f) * (float)i;

    float apogee = PredictApogee(h, v, u);

    float objectiveVal = alpha * (href - apogee)*(href - apogee) + (1.0f - alpha) * (u - u_prev)*(u - u_prev);

    if (objectiveVal < min_objectiveVal) {
      min_objectiveVal = objectiveVal;
        u_opt = u;
    }
  }

  return u_opt;
}

// ---  embedded functions

// this functions returns 1 if launch is detected
// should use interrupt
int LaunchDetected() {
  return 1;
}

// this function returns 1 if coast phase has been detected
// uses both accelerometer data and time since launch - can place weightings on each
// - should use interrupt
int CoastDetected() {
    // need to update to use accelerometer
  if (time_since_launch > (burn_time + active_time_offset)) {
    return 1;
  } else {
    return 0;
  }

}

// this function returns 1 if apogee is detected
// should use interrupt
int ApogeeDetected() {
  if (v < 100 && h > 100)
}

// i want control loop to run at fixed frequency - using timer/interupt?
 
// need to log altitude, velocity, orientation, control input, predicted apogee, drag coefficent to sd card - ill do later


