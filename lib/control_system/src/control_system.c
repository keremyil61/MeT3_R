/**
 * @file control_system.c
 * @brief Control system implementation.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "control_system.h"
#include "safety_system.h"
#include "udp_interface.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <math.h>

static const char *TAG = "Control System"; /**< Tag for logging purposes */

static control_system_config_t cfg = {0}; /**< Configuration for the control system */

static EventGroupHandle_t control_system_event_group = NULL; /**< Event group for control system events */
#define CONTROL_SYSTEM_INITIALIZED_BIT BIT0                  /**< Bit indicating control system is initialized in the event group */

#define TELEMETRY_PERIOD_MS 100 /**< Period for sending telemetry samples to the host [ms] */

esp_err_t control_system_init(const control_system_config_t *config)
{
    ESP_LOGI(TAG, "Initializing control system...");

    // Create control system event group if it doesn't exist
    if (control_system_event_group == NULL)
    {
        control_system_event_group = xEventGroupCreate();
        if (control_system_event_group == NULL)
        {
            ESP_LOGE(TAG, "Failed to create control system event group");
            return ESP_FAIL;
        }
    }
    else if (xEventGroupGetBits(control_system_event_group) & CONTROL_SYSTEM_INITIALIZED_BIT)
    {
        ESP_LOGW(TAG, "Control system already initialized.");
        return ESP_OK;
    }

    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Initialize all control system components
    ESP_ERROR_CHECK(encoder_driver_init(&cfg.encoder_config));
    ESP_ERROR_CHECK(motor_driver_init(&cfg.motor_driver_config));
    ESP_ERROR_CHECK(motor_model_init(&cfg.motor_model_config));
    ESP_ERROR_CHECK(pd_controller_init(&cfg.pd_config));

    // Set the control system initialized bit in the event group
    xEventGroupSetBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_LOGI(TAG, "Control system initialized.");
    return ESP_OK;
}

void control_system_task(void *arg)
{
    // Register the control system task with the safety system
    ESP_ERROR_CHECK(safety_system_register_task());

    // Wait for the control system to be initialized before starting the main loop
    xEventGroupWaitBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    // Main control loop
    float shaft_angles[2] = {0.0f, 0.0f}; // Motor shaft angles from the encoders [rad]
    float q[2] = {0.0f, 0.0f};            // Joint positions (wheel travel) [m], index 0: left (A), 1: right (B)
    float qd[2] = {0.0f, 0.0f};           // Joint velocities [m/s]
    float Q[2] = {0.0f, 0.0f};            // Forces at the wheels [N]
    float U[2] = {0.0f, 0.0f};            // Motor voltages [V]
    TickType_t last_wake = xTaskGetTickCount();

    // Number of control cycles between two telemetry samples (100 ms / 5 ms = 20)
    const uint32_t telemetry_cycles = TELEMETRY_PERIOD_MS / cfg.task_period_ms;
    uint32_t cycle_counter = 0;

    while (!safety_system_is_shutting_down())
    {
        // 1. Read the sensors and calculate the joint positions and velocities
        encoder_driver_get_angles(shaft_angles);
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);

        // 2. P02 test: the left wheel (A) is turned by hand and is the setpoint for the right wheel (B)
        const float q_d_right = q[0];
        pd_controller_calc_Q(&q[1], &q_d_right, &Q[1]);
        Q[0] = 0.0f; // Left wheel is not controlled

        // 3. Motor model: force and velocity -> voltage
        motor_model_calc_voltage(Q, qd, U);
        U[0] = 0.0f; // Left motor stays without voltage (free spin, see config.h)
        motor_driver_set_voltage(U);

        // 4. Every 100 ms: send the joint positions to the host PC
        if (cycle_counter % telemetry_cycles == 0)
        {
            udp_interface_add_control_sample(q[0], q[1]);
        }
        cycle_counter++;

        // Wait for the next cycle
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }

    // Cleanup and exit the task
    xEventGroupClearBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_ERROR_CHECK(safety_system_unregister_task());
    ESP_LOGI(TAG, "Control system task finished.");
    vTaskDelete(NULL);
}
