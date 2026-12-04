/**
 * @file tcp_kinematics.h
 * @brief Kinematics of the end effector (TCP) of a differential drive robot (P06).
 * @author Kerem Yilmaz
 * @date 05.12.2026
 * @version 1.0
 *
 * The TCP is a point fixed to the robot at the position r_TCP = [r_x, r_y] in the robot frame {R}.
 * Unlike the robot itself, the TCP can move freely in the plane (holonomic), as long as r_x != 0.
 *
 * Forward kinematics (robot velocity -> TCP velocity, both in the robot frame):
 * \f[ \begin{pmatrix} v_{TCP,x} \\ v_{TCP,y} \end{pmatrix} = \begin{pmatrix} v_{R,x} - \omega_R \cdot r_y \\ \omega_R \cdot r_x \end{pmatrix} \f]
 *
 * Inverse kinematics (TCP velocity -> robot velocity, with v_R,y = 0):
 * \f[ \begin{pmatrix} v_{R,x} \\ \omega_R \end{pmatrix} = \begin{pmatrix} 1 & r_y / r_x \\ 0 & 1 / r_x \end{pmatrix} \cdot \begin{pmatrix} v_{TCP,x} \\ v_{TCP,y} \end{pmatrix} \f]
 */

#pragma once

#include <esp_err.h>

/**
 * @brief TCP kinematics configuration structure
 */
typedef struct
{
    float r_tcp_x; /**< x position of the TCP in the robot frame [m], must not be 0 (singularity) */
    float r_tcp_y; /**< y position of the TCP in the robot frame [m] */
} tcp_kinematics_config_t;

/**
 * @brief Initializes the TCP kinematics.
 * @param config Pointer to the configuration structure.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if r_tcp_x is 0 (TCP on the wheel axis).
 */
esp_err_t tcp_kinematics_init(const tcp_kinematics_config_t *config);

/**
 * @brief Calculates the TCP position in the global frame from the robot pose.
 * @param xi Robot pose in the global frame [x, y, phi] [m, m, rad].
 * @param r_tcp Returns the TCP position in the global frame [x, y] [m].
 */
void tcp_kinematics_calc_position(const float xi[3], float r_tcp[2]);

/**
 * @brief Forward kinematics: robot velocity -> TCP velocity (both in the robot frame).
 * @param xid_R Robot velocity in the robot frame [v_x, v_y, omega] [m/s, m/s, rad/s].
 * @param v_tcp Returns the TCP velocity in the robot frame [v_x, v_y] [m/s].
 */
void tcp_kinematics_calc_fw_kin(const float xid_R[3], float v_tcp[2]);

/**
 * @brief Inverse kinematics: TCP velocity -> robot velocity (both in the robot frame).
 * @param v_tcp Desired TCP velocity in the robot frame [v_x, v_y] [m/s].
 * @param xid_R Returns the robot velocity in the robot frame [v_x, v_y = 0, omega] [m/s, m/s, rad/s].
 */
void tcp_kinematics_calc_inv_kin(const float v_tcp[2], float xid_R[3]);
