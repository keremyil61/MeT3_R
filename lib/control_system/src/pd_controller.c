/**
 * @file pd_controller.c
 * @brief PD position controller implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "pd_controller.h"
#include "common_math.h"
#include <stdlib.h>
#include <string.h>

static pd_controller_config_t cfg = {0}; /**< Configuration for the PD position controller */

static float *e_prev = NULL; /**< Pointer to store the previous position errors */

esp_err_t pd_controller_init(const pd_controller_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.kp < 0.0f ||
        cfg.kd < 0.0f ||
        cfg.M == NULL ||
        cfg.dim <= 0)
    {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < cfg.dim; i++)
    {
        if (cfg.M[i * cfg.dim + i] <= 0.0f) // Check diagonal elements of the mass matrix
        {
            return ESP_FAIL;
        }
    }

    // Allocate memory for the previous position errors
    e_prev = malloc(sizeof(float) * cfg.dim);
    if (e_prev == NULL)
    {
        return ESP_FAIL;
    }

    // Initialize the previous position errors to zero
    memset(e_prev, 0, sizeof(float) * cfg.dim);

    return ESP_OK;
}

void pd_controller_cleanup(void)
{
    if (e_prev != NULL)
    {
        free(e_prev);
        e_prev = NULL;
    }
}

void pd_controller_calc_Q(const float *q, const float *q_d, float *Q)
{
    float e[cfg.dim];     // Position error e = q_d - q
    float e_dot[cfg.dim]; // Derivative of the position error
    float qdd_c[cfg.dim]; // Controlled acceleration

    // Position error
    for (uint8_t i = 0; i < cfg.dim; i++)
    {
        e[i] = q_d[i] - q[i];
    }

    // Derivative of the error (also stores e as the new previous error)
    derivative(e, e_prev, &cfg.dt, e_dot, cfg.dim);

    // Cascaded kinematic PD controller: qdd_c = kd * (kp * e + e_dot)
    for (uint8_t i = 0; i < cfg.dim; i++)
    {
        qdd_c[i] = cfg.kd * (cfg.kp * e[i] + e_dot[i]);
    }

    // Force/torque from the mass matrix: Q = M * qdd_c
    matrix_vector_multiplication(cfg.M, qdd_c, Q, cfg.dim, cfg.dim);
}
