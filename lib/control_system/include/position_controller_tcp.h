/**
 * @file position_controller_tcp.h
 * @brief Position controller for the end effector (TCP) of a differential drive robot (P06).
 * @author Kerem Yilmaz
 * @date 05.12.2026
 * @version 1.0
 *
 * The TCP can move freely in the plane, so a simple vector position controller is enough
 * (script, section 3.5.6.1):
 * \f[ {}^{G}e = {}^{G}r_{TCP,d} - {}^{G}r_{TCP}, \qquad {}^{G}v_{TCP,c} = k_p \cdot {}^{G}e \f]
 * The velocity is limited by its norm, so the TCP stays on the straight line to the target.
 * The velocity is then rotated into the robot frame and converted with the inverse TCP kinematics.
 *
 * Usage is the same as for the position controller of the differential drive:
 * set_target() and abort() are called by the sequencer, run() by the control loop.
 */

#pragma once

#include <esp_err.h>
#include <stdbool.h>

/**
 * @brief Configuration structure of the TCP position controller
 */
typedef struct
{
    float kp;                 /**< Proportional gain [1/s] */
    float max_velocity;       /**< Maximum TCP velocity (norm) [m/s] */
    float max_angular_velocity; /**< Maximum rotational velocity of the robot [rad/s] */
    float position_tolerance; /**< Target reached within [m] */
} position_controller_tcp_config_t;

/**
 * @brief Initializes the TCP position controller.
 * @param config Pointer to the configuration structure.
 * @return ESP_OK on success, an error code otherwise.
 */
esp_err_t position_controller_tcp_init(const position_controller_tcp_config_t *config);

/**
 * @brief Sets a new target position of the TCP in the global frame.
 * @param r_d Target position [x, y] [m].
 * @return true if the target was set, false for a NULL pointer.
 */
bool position_controller_tcp_set_target(const float r_d[2]);

/**
 * @brief Checks if the target has been reached.
 * @return true if the target has been reached (or no target is active).
 */
bool position_controller_tcp_is_target_reached(void);

/**
 * @brief Requests an abort of the current motion (the robot stops in the next call of run()).
 */
void position_controller_tcp_abort(void);

/**
 * @brief Runs the TCP position controller (call in every cycle of the control loop, does not block).
 * @param r_tcp Current TCP position in the global frame [x, y] [m].
 * @param phi Current robot orientation in the global frame [rad].
 * @param v_tcp_R Returns the desired TCP velocity in the robot frame [v_x, v_y] [m/s].
 */
void position_controller_tcp_run(const float r_tcp[2], float phi, float v_tcp_R[2]);
