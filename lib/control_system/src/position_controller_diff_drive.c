/**
 * @file position_controller_diff_drive.c
 * @brief Cartesian position controller for differential drive robots implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "position_controller_diff_drive.h"
#include "common_math.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <math.h>

static position_controller_config_t cfg = {0}; /**< Configuration for the position controller */

static EventGroupHandle_t event_group = NULL; /**< Event group for position controller events */
#define TARGET_REACHED_BIT BIT0               /**< Bit for target reached event */
#define TARGET_ABORTED_BIT BIT1               /**< Bit for target aborted event */

static float _xi_d[3] = {0.0f, 0.0f, 0.0f};  /**< Desired position and orientation in the global frame [x, y, phi] */
static SemaphoreHandle_t _xi_d_mutex = NULL; /**< Mutex for protecting access to shared desired position and orientation */

esp_err_t position_controller_init(const position_controller_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.position_tolerance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    // Create an event group for position controller events
    event_group = xEventGroupCreate();
    if (event_group == NULL)
    {
        return ESP_FAIL;
    }

    // Set the initial state of the event group
    xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
    xEventGroupClearBits(event_group, TARGET_ABORTED_BIT);

    // Create a mutex for protecting access to shared desired position and orientation
    _xi_d_mutex = xSemaphoreCreateMutex();
    if (_xi_d_mutex == NULL)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

bool position_controller_set_target(const float xi_d[3])
{
    if (xi_d == NULL)
    {
        return false;
    }

    // Update the desired position and orientation
    xSemaphoreTake(_xi_d_mutex, portMAX_DELAY);
    for (int i = 0; i < 3; i++)
    {
        _xi_d[i] = xi_d[i];
    }
    xSemaphoreGive(_xi_d_mutex);

    // Clear the target reached bit
    xEventGroupClearBits(event_group, TARGET_REACHED_BIT);
    return true;
}

bool position_controller_is_target_reached(void)
{
    return (xEventGroupGetBits(event_group) & TARGET_REACHED_BIT) != 0;
}

void position_controller_abort(void)
{
    // Set the target aborted bit
    xEventGroupSetBits(event_group, TARGET_ABORTED_BIT);
}

void position_controller_run(const float xi[3], float xid_d[3])
{
    // Default output: robot stands still
    xid_d[0] = 0.0f;
    xid_d[1] = 0.0f;
    xid_d[2] = 0.0f;

    // Copy the target pose (hold the mutex only for copying)
    float xi_d[3];
    xSemaphoreTake(_xi_d_mutex, portMAX_DELAY);
    for (int i = 0; i < 3; i++)
    {
        xi_d[i] = _xi_d[i];
    }
    xSemaphoreGive(_xi_d_mutex);

    // Abort requested: clear the request, stop and go idle
    if (xEventGroupGetBits(event_group) & TARGET_ABORTED_BIT)
    {
        xEventGroupClearBits(event_group, TARGET_ABORTED_BIT);
        xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
        return;
    }

    // Nothing to do
    if (xEventGroupGetBits(event_group) & TARGET_REACHED_BIT)
    {
        return;
    }

    // Distance to the target position (rho)
    const float dx = xi_d[0] - xi[0];
    const float dy = xi_d[1] - xi[1];
    const float rho = sqrtf(dx * dx + dy * dy);

    // Orientation error to the target orientation
    float dphi = xi_d[2] - xi[2];
    constrain_angle_to_pm_pi(&dphi);

    float v_x = 0.0f;
    float omega = 0.0f;

    if (rho < cfg.position_tolerance)
    {
        // Position reached: done if the orientation is reached as well
        if (fabsf(dphi) < cfg.orientation_tolerance)
        {
            xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
            return;
        }
        // Additional task: correct the remaining orientation error by turning on the spot
        omega = cfg.k2 * dphi;
    }
    else
    {
        // gamma: angle between the robot orientation and the direction to the target
        float gamma = atan2f(dy, dx) - xi[2];
        constrain_angle_to_pm_pi(&gamma);

        // delta: angle between the direction to the target and the target orientation
        float delta = gamma + xi[2] - xi_d[2];
        constrain_angle_to_pm_pi(&delta);

        // Translational velocity (algorithm 3.3)
        v_x = cfg.k1 * rho * cosf(gamma);

        // Rotational velocity (for gamma -> 0: sin(gamma) / gamma -> 1)
        if (fabsf(gamma) > 1e-4f)
        {
            omega = cfg.k2 * gamma + cfg.k1 * sinf(gamma) * cosf(gamma) / gamma * (gamma + cfg.k3 * delta);
        }
        else
        {
            omega = cfg.k2 * gamma + cfg.k1 * cosf(gamma) * (gamma + cfg.k3 * delta);
        }
    }

    // Limit the velocities to the maximum values of the configuration
    xid_d[0] = fmaxf(-cfg.max_linear_velocity_x, fminf(v_x, cfg.max_linear_velocity_x));
    xid_d[2] = fmaxf(-cfg.max_angular_velocity, fminf(omega, cfg.max_angular_velocity));
}
