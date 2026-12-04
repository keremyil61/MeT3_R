/**
 * @file position_controller_tcp.c
 * @brief Position controller for the end effector (TCP) of a differential drive robot (P06).
 * @author Kerem Yilmaz
 * @date 05.12.2026
 * @version 1.0
 */

#include "position_controller_tcp.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <math.h>

static position_controller_tcp_config_t cfg = {0}; /**< Configuration of the TCP position controller */

static EventGroupHandle_t event_group = NULL; /**< Event group: target reached / aborted */
#define TARGET_REACHED_BIT BIT0               /**< Target reached (or no target active) */
#define TARGET_ABORTED_BIT BIT1               /**< Abort requested by the sequencer */

static float _r_d[2] = {0.0f, 0.0f};        /**< Target position of the TCP in the global frame [m] */
static SemaphoreHandle_t _r_d_mutex = NULL; /**< Protects _r_d (written by the sequencer, read by the control task) */

esp_err_t position_controller_tcp_init(const position_controller_tcp_config_t *config)
{
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    if (cfg.kp <= 0.0f || cfg.max_velocity <= 0.0f || cfg.max_angular_velocity <= 0.0f || cfg.position_tolerance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    event_group = xEventGroupCreate();
    _r_d_mutex = xSemaphoreCreateMutex();
    if (event_group == NULL || _r_d_mutex == NULL)
    {
        return ESP_FAIL;
    }

    // Idle at start: no target
    xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
    xEventGroupClearBits(event_group, TARGET_ABORTED_BIT);
    return ESP_OK;
}

bool position_controller_tcp_set_target(const float r_d[2])
{
    if (r_d == NULL)
    {
        return false;
    }
    xSemaphoreTake(_r_d_mutex, portMAX_DELAY);
    _r_d[0] = r_d[0];
    _r_d[1] = r_d[1];
    xSemaphoreGive(_r_d_mutex);

    xEventGroupClearBits(event_group, TARGET_REACHED_BIT);
    return true;
}

bool position_controller_tcp_is_target_reached(void)
{
    return (xEventGroupGetBits(event_group) & TARGET_REACHED_BIT) != 0;
}

void position_controller_tcp_abort(void)
{
    xEventGroupSetBits(event_group, TARGET_ABORTED_BIT);
}

void position_controller_tcp_run(const float r_tcp[2], float phi, float v_tcp_R[2])
{
    // Default output: TCP stands still
    v_tcp_R[0] = 0.0f;
    v_tcp_R[1] = 0.0f;

    // Copy the target (hold the mutex only for copying)
    float r_d[2];
    xSemaphoreTake(_r_d_mutex, portMAX_DELAY);
    r_d[0] = _r_d[0];
    r_d[1] = _r_d[1];
    xSemaphoreGive(_r_d_mutex);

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

    // Position error in the global frame
    const float e_x = r_d[0] - r_tcp[0];
    const float e_y = r_d[1] - r_tcp[1];
    const float e_norm = sqrtf(e_x * e_x + e_y * e_y);

    // Target reached?
    if (e_norm < cfg.position_tolerance)
    {
        xEventGroupSetBits(event_group, TARGET_REACHED_BIT);
        return;
    }

    // Vector position controller: speed from the norm of the error, limited, along the unit vector of the error
    const float speed = fminf(cfg.kp * e_norm, cfg.max_velocity);
    const float v_G_x = speed * e_x / e_norm;
    const float v_G_y = speed * e_y / e_norm;

    // Rotate the velocity from the global frame into the robot frame (rotation by -phi)
    const float c = cosf(phi);
    const float s = sinf(phi);
    v_tcp_R[0] = c * v_G_x + s * v_G_y;
    v_tcp_R[1] = -s * v_G_x + c * v_G_y;
}
