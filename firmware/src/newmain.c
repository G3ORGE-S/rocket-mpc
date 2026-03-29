#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_timer.h"

#include "DynamicsNew.h"

// ---- globals ----
volatile int control_flag = 0;

// state
float h = 0.0f;
float v = 0.0f;

// control
float u = 0.0f;
float u_prev = 0.0f;

// params
float dt = 0.02f; // 50 Hz


// ---- constants ----
float g = 9.81f;
float rho = 1.0f;

// rocket parameters
float A = 3.1415962f*(0.084f/2.0f)*(0.084f/2.0f);
float m_initial = 2.5;
float m_final = 2;

float Cd_active = 0.5f;

// control
float href = 475.0f;
float u_max = 70.0f;
float u_min = 0.0f;

// logging
#define MAX_SIZE 1000
float altitude_history[MAX_SIZE];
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

    printf("Phase 1: MPC test starting\n");

    setup_timer();
    setup_servo();

    while (1) {

        if (control_flag) {

            control_flag = 0;

            // ---- simulate dynamics ----
            rk4(&h, &v, 0.0f, 0.5f, dt);  // replace with sensor add some point

            // ---- run MPC ----
            int start = esp_timer_get_time();

            u = OptimiseControlInput(h, v, u_prev);

            int end = esp_timer_get_time();

            // ---- actuator ----
            set_servo(u);

            u_prev = u;

            // ---- debug ----
            printf("h=%.2f v=%.2f u=%.2f dt_us=%d\n", h, v, u, (end - start));


           // -- log
           time_history[iteration] = start;
           altitude_history[iteration] = h;
           control_input_history[iteration] = u;
        }
    }
}