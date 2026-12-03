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

#define ENCODER_READ_PERIOD_MS 100 /**< Period for reading the encoders and sending them to the host [ms] */

/**
 * @brief Triangle wave with period 1 and range [0, 1].
 * triangle(0) = 0, triangle(0.5) = 1, triangle(1) = 0, ...
 * @param x Input value [-]
 * @return Triangle wave value in the range [0, 1]
 */
static float triangle(float x)
{
    float frac = x - floorf(x);           // Fractional part of x, range [0, 1)
    return 1.0f - fabsf(2.0f * frac - 1.0f); // 0 -> 1 -> 0 over one period
}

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
    float shaft_angles[2] = {0.0f, 0.0f};
    TickType_t last_wake = xTaskGetTickCount();

    // Number of control cycles between two encoder readings (100 ms / 5 ms = 20)
    const uint32_t encoder_read_cycles = ENCODER_READ_PERIOD_MS / cfg.task_period_ms;
    uint32_t cycle_counter = 0;

    // Motor voltages [V], index 0: left motor (A), index 1: right motor (B)
    float motor_voltages[2] = {0.0f, 0.0f};

    while (!safety_system_is_shutting_down())
    {
        // Every 100 ms: read the encoder positions and send them to the host PC
        if (cycle_counter % encoder_read_cycles == 0)
        {
            encoder_driver_get_angles(shaft_angles);
            udp_interface_add_control_sample(shaft_angles[0], shaft_angles[1]);
        }

        // Every cycle: set the motor voltages according to the test signal of task 1.4
        //   U_L = sin(0.2 * pi * t)              -> sine, amplitude 1 V, period 10 s
        //   U_R = 2 * triangle(0.5 * t) - 1      -> triangle, range [-1, 1] V, period 2 s
        // The motors only turn in safety level SL_ACTIVE (the safety system disables them otherwise).
        const float t = (float)cycle_counter * (float)cfg.task_period_ms / 1000.0f; // Time since start [s]
        motor_voltages[0] = sinf(0.2f * (float)M_PI * t);
        motor_voltages[1] = 2.0f * triangle(0.5f * t) - 1.0f;
        motor_driver_set_voltage(motor_voltages);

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
