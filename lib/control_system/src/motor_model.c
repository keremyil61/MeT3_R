/**
 * @file motor_model.c
 * @brief Motor model implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "motor_model.h"
#include "common_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static motor_model_config_t cfg = {0}; /**< Configuration for the motor model */

static float *q_prev = NULL; /**< Pointer to the previous joint position for velocity calculation */

esp_err_t motor_model_init(const motor_model_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.params == NULL ||
        cfg.nr_of_motors <= 0)
    {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < cfg.nr_of_motors; i++)
    {
        if (cfg.params[i].transmission_ratio <= 0.0f ||
            cfg.params[i].armature_resistance <= 0.0f ||
            cfg.params[i].motor_constant <= 0.0f ||
            cfg.params[i].max_torque_intermittent <= 0.0f ||
            cfg.params[i].max_velocity <= 0.0f)
        {
            return ESP_FAIL;
        }
    }

    // Allocate memory for the previous joint positions based on the number of motors
    q_prev = malloc(sizeof(float) * cfg.nr_of_motors);
    if (q_prev == NULL)
    {
        return ESP_FAIL;
    }

    // Initialize the previous joint positions to zero
    memset(q_prev, 0, sizeof(float) * cfg.nr_of_motors);

    return ESP_OK;
}

void motor_model_cleanup(void)
{
    if (q_prev != NULL)
    {
        free(q_prev);
        q_prev = NULL;
    }
}

void motor_model_calc_q(const float *shaft_angles, float *q)
{
    for (uint8_t i = 0; i < cfg.nr_of_motors; i++)
    {
        // Joint position from the input shaft angle: q = phi / i
        q[i] = shaft_angles[i] / cfg.params[i].transmission_ratio;

        // Invert the direction if the motor is mounted the other way round
        if (cfg.params[i].invert_direction)
        {
            q[i] = -q[i];
        }
    }
}

void motor_model_calc_qd(const float *q, float *qd)
{
    // Numerical derivative: qd = (q_k - q_k-1) / dt (also stores q as the new previous value)
    derivative(q, q_prev, &cfg.dt, qd, cfg.nr_of_motors);
}

void motor_model_calc_voltage(const float *Q, const float *qd, float *U)
{
    for (uint8_t i = 0; i < cfg.nr_of_motors; i++)
    {
        const motor_model_params_t *p = &cfg.params[i];

        // Torque at the input shaft: M = Q / i, limited to the maximum intermittent torque
        float M = Q[i] / p->transmission_ratio;
        M = fmaxf(-p->max_torque_intermittent, fminf(M, p->max_torque_intermittent));

        // Velocity of the input shaft: omega = qd * i
        const float omega = qd[i] * p->transmission_ratio;

        // Armature current: I = M / k_M
        const float I = M / p->motor_constant;

        // Motor voltage: U = R * I + k_M * omega (resistive part + back EMF)
        // Q and qd are given in joint direction, so the inversion applies to the whole voltage
        U[i] = p->armature_resistance * I + p->motor_constant * omega;
        if (p->invert_direction)
        {
            U[i] = -U[i];
        }
    }
}
