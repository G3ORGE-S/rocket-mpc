#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"

/**
 * MPC control task
 * - Runs on a dedicated core at fixed 15ms interval (configurable via loop_dt)
 * - Reads latest sensor data from sensor_queue (non-blocking peek)
 * - Runs MPC optimization algorithm
 * - Commands servo/actuator based on optimal control input
 * - Logs flight data to RAM (can be written to SD post-flight)
 */
void mpc_task(void *arg);