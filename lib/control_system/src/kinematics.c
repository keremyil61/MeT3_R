/**
 * @file kinematics.c
 * @brief Kinematics implementation for the robot system.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "kinematics.h"
#include "common_math.h"
#include <math.h>

static kinematics_config_t cfg = {0}; /**< Configuration for the kinematics module */

esp_err_t kinematics_init(const kinematics_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.wheel_distance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

void kinematics_calc_fw_kin_odom(const float qd[2], float xi[3], float xid[3])
{
    // Forward kinematics: robot velocities in the robot frame
    //   v_x   = (qd_L + qd_R) / 2
    //   omega = (qd_R - qd_L) / B
    const float v_x = 0.5f * (qd[0] + qd[1]);
    const float omega = (qd[1] - qd[0]) / cfg.wheel_distance;

    // Rotate into the global frame (v_y = 0 in the robot frame, non-holonomic)
    const float phi = xi[2];
    xid[0] = cosf(phi) * v_x;
    xid[1] = sinf(phi) * v_x;
    xid[2] = omega;

    // Odometry: integrate the global velocities to the pose
    integral(xi, xid, &cfg.dt, 3);
    constrain_angle_to_pm_pi(&xi[2]);
}

void kinematics_calc_inv_kin(const float xid_d[3], float qd_d[2])
{
    // Inverse kinematics (xid_d[1] = v_y is ignored, the robot cannot move sideways)
    //   qd_L = v_x - omega * B / 2
    //   qd_R = v_x + omega * B / 2
    const float half_B = 0.5f * cfg.wheel_distance;
    qd_d[0] = xid_d[0] - xid_d[2] * half_B;
    qd_d[1] = xid_d[0] + xid_d[2] * half_B;
}
