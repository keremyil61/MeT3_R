/**
 * @file tcp_kinematics.c
 * @brief Kinematics of the end effector (TCP) of a differential drive robot (P06).
 * @author Kerem Yilmaz
 * @date 05.12.2026
 * @version 1.0
 */

#include "tcp_kinematics.h"
#include <stddef.h>
#include <math.h>

static tcp_kinematics_config_t cfg = {0}; /**< Configuration of the TCP kinematics */

esp_err_t tcp_kinematics_init(const tcp_kinematics_config_t *config)
{
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // The TCP must not lie on the wheel axis (r_x = 0): there it cannot move sideways (singularity)
    if (fabsf(cfg.r_tcp_x) < 1e-3f)
    {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

void tcp_kinematics_calc_position(const float xi[3], float r_tcp[2])
{
    // Rotate the TCP offset by the robot orientation and add the robot position
    const float c = cosf(xi[2]);
    const float s = sinf(xi[2]);
    r_tcp[0] = xi[0] + c * cfg.r_tcp_x - s * cfg.r_tcp_y;
    r_tcp[1] = xi[1] + s * cfg.r_tcp_x + c * cfg.r_tcp_y;
}

void tcp_kinematics_calc_fw_kin(const float xid_R[3], float v_tcp[2])
{
    // v_TCP = v_R + omega x r_TCP (v_R,y = 0)
    v_tcp[0] = xid_R[0] - xid_R[2] * cfg.r_tcp_y;
    v_tcp[1] = xid_R[2] * cfg.r_tcp_x;
}

void tcp_kinematics_calc_inv_kin(const float v_tcp[2], float xid_R[3])
{
    // omega follows from the sideways velocity of the TCP, v_x from the forward velocity
    const float omega = v_tcp[1] / cfg.r_tcp_x;
    xid_R[0] = v_tcp[0] + omega * cfg.r_tcp_y; // = v_TCP,x + r_y / r_x * v_TCP,y
    xid_R[1] = 0.0f;                           // A differential drive cannot move sideways
    xid_R[2] = omega;
}
