#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_timer.h"

#include "DynamicsNew.h"
#include "RocketVariables.h"

// ---- globals ----
volatile int control_flag = 0;

// control
float u = 0.0f;
float u_prev = 0.0f;

// params
float dt = 0.02f; // 50 Hz

// sim stuff 
// inject h = 100m and v = 150m/s when coast detected  - NOT FOR REALTIME USE
int sim_status = 1; // INJECTING SENSOR DATA - NOT FOR REAL FLIGHT USE

float h_coast_start_sim = 100.0f;
float v_coast_start_sim = 150.0f;


// logging
#define MAX_SIZE 1000
int iteration = 0;
float altitude_history[MAX_SIZE];
float velocity_history[MAX_SIZE];
float control_input_history[MAX_SIZE];
float time_history[MAX_SIZE];

// ---- TIMER ISR ----
void IRAM_ATTR timer_isr(void* arg) {
    control_flag = 1;
}

void setup_timer() {

    const esp_timer_create_args_t timer_args = {
        .callback = &timer_isr,
        .name = "control_timer"
    };

    esp_timer_handle_t timer;
    esp_timer_create(&timer_args, &timer);

    // 20 ms = 50 Hz
    esp_timer_start_periodic(timer, 20000);
}

// void setup_servo() {

//     ledc_timer_config_t timer = {
//         .speed_mode = LEDC_LOW_SPEED_MODE,
//         .timer_num = LEDC_TIMER_0,
//         .duty_resolution = LEDC_TIMER_16_BIT,
//         .freq_hz = 50
//     };
//     ledc_timer_config(&timer);

//     ledc_channel_config_t channel = {
//         .gpio_num = 18,
//         .speed_mode = LEDC_LOW_SPEED_MODE,
//         .channel = LEDC_CHANNEL_0,
//         .timer_sel = LEDC_TIMER_0,
//         .duty = 0
//     };
//     ledc_channel_config(&channel);
// }

// void set_servo(float angle) {

//     // clamp
//     if (angle < 0.0f) angle = 0.0f;
//     if (angle > 70.0f) angle = 70.0f;

//     // map to pulse (~1ms–2ms)
//     float duty = 3277 + (angle / 70.0f) * 3277;

//     ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)duty);
//     ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
// }

void app_main(void) {

  if (sim_status == 1) {
    state.h = h_coast_start_sim;
    state.v = v_coast_start_sim;
  } else {
    state.h = 0.0;
    state.v = 0.0;
  }

  printf("Phase 1: MPC test starting\n");

  setup_timer();
  // setup_servo();

  vTaskDelay(pdMS_TO_TICKS(2000));

  // need to trigger this on launch interrupt
  int launch_time = esp_timer_get_time();
  int start_time;
  int end_time;

    while (1) {

        if (control_flag) {

            control_flag = 0;

            // ---- simulate dynamics ----
            rk4(&state.h, &state.v, 0.0f, 0.5f, m_final, dt);  // replace with sensor add some point

            // ---- run MPC ----
            start_time = esp_timer_get_time();

            u = OptimiseControlInput(state.h, state.v, u_prev);

            end_time = esp_timer_get_time();

            // ---- actuator ----
            // set_servo(u);

            u_prev = u;

            // ---- debug ----
            printf("h=%.2f v=%.2f u=%.2f dt_us=%d\n", state.h, state.v, u, (end_time - start_time));


           // -- log to array for now
           time_history[iteration] = start_time;
           altitude_history[iteration] = state.h;
           velocity_history[iteration] = state.v;
           control_input_history[iteration] = u;
           iteration++;
        }
    }

  for (int i = 0; i < iteration; i++) {
    printf("t = %.2f, h=%.2f v=%.2f u=%.2f optimise_time = %d\n", time_history[i], altitude_history[i], velocity_history[i], control_input_history[i], (end_time - start_time));
  }
}

// need launch interrupt

// apogee interrupt

// coast phase interrupt