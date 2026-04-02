#include "mpc_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "app_init.h"
#include "app_config.h"
#include "app_events.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "DynamicsNew.h"
#include "RocketVariables.h"

static const char *TAG = "mpc_task";

// ---- globals (copied from your control loop) ----
volatile int control_flag = 0;

// control
float u = 0.0f;
float u_prev = 0.0f;

// logging
#define MAX_LOG_SIZE 2000
int iteration = 0;
float altitude_history[MAX_LOG_SIZE];
float velocity_history[MAX_LOG_SIZE];
float control_input_history[MAX_LOG_SIZE];
float predicted_apogee_history[MAX_LOG_SIZE];
float optimise_time_history[MAX_LOG_SIZE];
float loop_time_history[MAX_LOG_SIZE];
uint64_t time_history[MAX_LOG_SIZE];

// ---- Timer ISR ----
static esp_timer_handle_t mpc_timer = NULL;

void IRAM_ATTR mpc_timer_isr(void* arg) {
    control_flag = 1;
}

static void setup_mpc_timer(float dt_ms) {
    const esp_timer_create_args_t timer_args = {
        .callback = &mpc_timer_isr,
        .arg = NULL,
        .name = "mpc_timer"
    };
    
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &mpc_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(mpc_timer, (uint64_t)(dt_ms * 1000.0f)));
    
    ESP_LOGI(TAG, "MPC timer started: %.1f ms period", dt_ms);
}

// ---- MPC Task ----
void mpc_task(void *arg)
{
    // Wait for sensor task to initialize
    xEventGroupWaitBits(
        system_events,
        EVT_IMU_OK,
        pdFALSE,
        pdTRUE,
        pdMS_TO_TICKS(5000)
    );
    
    // Initialize MPC state
    state.h = 0.0f;
    state.v = 0.0f;
    u = 0.0f;
    u_prev = 0.0f;
    
    // Setup timer to trigger control loop at loop_dt interval
    setup_mpc_timer(loop_dt * 1000.0f);  // loop_dt is from RocketVariables.h (in seconds)
    
    ESP_LOGI(TAG, "MPC task started. Reading from sensor_queue with period=%.1f ms", loop_dt * 1000.0f);
    
    sensor_sample_t latest_sample = {0};
    uint64_t apogee_detection_time = 0;
    bool in_coast_phase = false;
    
    while (1)
    {
        // Wait for timer tick
        while (!control_flag) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        control_flag = 0;
        
        uint64_t loop_start_time = esp_timer_get_time();
        
        // ---- Read latest sensor data (non-blocking peek) ----
        if (xQueuePeek(sensor_queue, &latest_sample, 0) == pdTRUE)
        {
            // Check sensor health
            if (!latest_sample.imu_ok) {
                ESP_LOGW(TAG, "IMU data invalid at t=%lu ms", (unsigned long)latest_sample.t_ms);
                continue;
            }
            
            // ---- Convert sensor data to state ----
            // Map accelerometer reading to altitude/velocity estimates
            // This is simplified; you may need a proper state estimator (EKF)
            float accel_z = (float)latest_sample.az / 16384.0f * 9.81f;  // MPU6050: ±2g, 16384 LSB/g
            
            // TODO: Implement proper state estimation here
            // For now, using barometer if available
            if (latest_sample.baro_ok) {
                // Convert pressure to altitude (simplified: sea level = 101325 Pa)
                // h = 44330.0 * (1.0 - pow(pressure / 101325.0, 1.0/5.255))
                // For now, just use the pressure reading
                state.h += accel_z * loop_dt;  // Simple integration
            }
            
            // ---- Check for coast phase ----
            if (!in_coast_phase && state.v > 0.0f && accel_z < 0.5f) {
                in_coast_phase = true;
                apogee_detection_time = latest_sample.t_ms;
                ESP_LOGI(TAG, "Coast phase detected at h=%.2f m, v=%.2f m/s", state.h, state.v);
            }
            
            if (in_coast_phase) {
                // ---- Run MPC ----
                uint64_t mpc_start_time = esp_timer_get_time();
                
                u = OptimiseControlInputBinarySearchConstraint(state.h, state.v, u_prev, iteration);
                
                uint64_t mpc_end_time = esp_timer_get_time();
                float mpc_time_ms = (float)(mpc_end_time - mpc_start_time) / 1000.0f;
                
                // ---- Predict apogee ----
                float h_pred = PredictApogee(state.h, state.v, u);
                
                // ---- Actuator command ----
                // set_servo(u);  // Uncomment when servo is integrated
                
                u_prev = u;
                
                // ---- Log data ----
                if (iteration < MAX_LOG_SIZE) {
                    time_history[iteration] = latest_sample.t_ms;
                    altitude_history[iteration] = state.h;
                    velocity_history[iteration] = state.v;
                    control_input_history[iteration] = u;
                    optimise_time_history[iteration] = mpc_time_ms;
                    predicted_apogee_history[iteration] = h_pred;
                    
                    uint64_t loop_end_time = esp_timer_get_time();
                    loop_time_history[iteration] = (float)(loop_end_time - loop_start_time) / 1000.0f;
                    
                    iteration++;
                }
                
                // Debug output (sparse to avoid congestion)
                if (iteration % 10 == 0) {
                    ESP_LOGI(TAG, "h=%.2f v=%.2f u=%.2f mpc_ms=%.2f h_pred=%.2f",
                             state.h, state.v, u, mpc_time_ms, h_pred);
                }
                
                // ---- Check for apogee ----
                if (ApogeeDetected()) {
                    ESP_LOGI(TAG, "Apogee detected!");
                    break;
                }
            }
            else {
                // Pre-coast phase: just accumulate sensor data
                // You might want to integrate acceleration here to estimate velocity/altitude
                ESP_LOGD(TAG, "Pre-coast: h=%.2f v=%.2f accel_z=%.2f", state.h, state.v, accel_z);
            }
        }
        else {
            // No sensor data available yet
            ESP_LOGW(TAG, "No sensor data in queue (iteration %d)", iteration);
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    
    // ---- Flight ended: dump logs ----
    ESP_LOGI(TAG, "=== Flight Summary ===");
    ESP_LOGI(TAG, "Total iterations: %d", iteration);
    
    for (int i = 0; i < iteration && i < MAX_LOG_SIZE; i++) {
        ESP_LOGI(TAG, "i=%3d t=%6lu h=%7.2f v=%7.2f u=%6.2f h_pred=%7.2f mpc_ms=%6.2f loop_ms=%6.2f",
                 i,
                 (unsigned long)time_history[i],
                 altitude_history[i],
                 velocity_history[i],
                 control_input_history[i],
                 predicted_apogee_history[i],
                 optimise_time_history[i],
                 loop_time_history[i]
        );
    }
    
    // Optionally: write logs to SD card
    // TODO: integrate with sd_logger if desired
    
    vTaskDelete(NULL);
}