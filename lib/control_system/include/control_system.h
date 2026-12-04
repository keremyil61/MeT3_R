/**
 * @file control_system.h
 * @brief Control system header file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 *
 * Example usage:
 * @code
 * // Initialize the control system with the desired configuration
 * control_system_config_t config = {
 *     .task_period_ms = 10,
 *     .motor_model_config = { ... },
 *     .kinematics_config = { ... }
 *     ...
 * };
 * control_system_init(&config);
 *
 * // Start the control system task
 * xTaskCreate(control_system_task, "control_system_task", 4096, NULL, 5, NULL);
 * @endcode
 */

#pragma once

#include <esp_err.h>
#include <stdint.h>
#include "encoder_driver.h"
#include "motor_driver.h"
#include "motor_model.h"
#include "pd_controller.h"
#include "pi_controller.h"
#include "kinematics.h"
#include "position_controller_diff_drive.h"
#include "tcp_kinematics.h"
#include "position_controller_tcp.h"
#include <stdbool.h>
/* Add other necessary includes here */

/**
 * @brief Operating mode of the control system (which exercise runs in the control loop)
 */
typedef enum
{
    CONTROL_SYSTEM_MODE_P01_TEST_SIGNAL = 1,    /**< P01: send the encoder angles, set the test voltages sin / triangle */
    CONTROL_SYSTEM_MODE_P02_FOLLOW = 2,         /**< P02: right wheel follows the left wheel (PD position control) */
    CONTROL_SYSTEM_MODE_P03_STEER_BY_WIRE = 31, /**< P03.1: both wheels follow each other (steer-by-wire) */
    CONTROL_SYSTEM_MODE_P03_VELOCITY = 32,      /**< P03.2: left wheel position = right wheel velocity setpoint (PI) */
    CONTROL_SYSTEM_MODE_P04_ODOMETRY = 41,      /**< P04.1: forward kinematics and odometry, no motor voltage */
    CONTROL_SYSTEM_MODE_P04_INV_KIN = 42,       /**< P04.2: inverse kinematics with a constant test velocity */
    CONTROL_SYSTEM_MODE_P05_POSITION = 50,      /**< P05: position control in the cartesian space (target via sequencer MOVE_TO) */
    CONTROL_SYSTEM_MODE_P06_TCP = 60,           /**< P06: TCP position control (target via sequencer MOVE_TO, phi ignored) */
} control_system_mode_t;

/**
 * @brief Control system configuration structure
 */
typedef struct
{
    control_system_mode_t control_mode;        /**< Exercise that runs in the control loop */
    float velocity_setpoint_gain;              /**< P03.2: velocity setpoint per setpoint wheel travel [1/s] */
    float max_wheel_velocity;                  /**< Maximum wheel velocity [m/s] (motor no-load speed at nominal voltage) */
    float test_xid_d[3];                       /**< P04.2: test velocity in the robot frame [v_x, v_y, omega] [m/s, m/s, rad/s] */
    uint32_t task_period_ms;                   /**< Control system task period in milliseconds */
    encoder_driver_config_t encoder_config;    /**< Configuration for the encoder driver */
    motor_driver_config_t motor_driver_config; /**< Configuration for the motor driver */
    motor_model_config_t motor_model_config;   /**< Configuration for the motor model */
    pd_controller_config_t pd_config;          /**< Configuration for the PD position controller */
    pi_controller_config_t pi_config;          /**< Configuration for the PI velocity controller */
    kinematics_config_t kinematics_config;     /**< Configuration for the kinematics */
    position_controller_config_t position_controller_config; /**< Configuration for the position controller (P05) */
    tcp_kinematics_config_t tcp_kinematics_config;           /**< Configuration for the TCP kinematics (P06) */
    position_controller_tcp_config_t position_controller_tcp_config; /**< Configuration for the TCP position controller (P06) */
    /* Add other configuration structures here */
} control_system_config_t;

/**
 * @brief Initializes the control system.
 *
 * This function sets up the control system, including creating the necessary event group for synchronization.
 * It should be called before starting the control system task.
 *
 * @param config Pointer to the control system configuration structure.
 *
 * @return ESP_OK on success, or an error code on failure.
 */
esp_err_t control_system_init(const control_system_config_t *config);

/**
 * @brief Control system task.
 *
 * This task is responsible for executing the control system logic, including reading sensors,
 * computing control outputs, and sending commands to actuators.
 * It waits for the control system to be initialized before starting its main loop.
 * The task runs periodically based on the defined task period in the configuration.
 *
 * @param arg Argument passed to the task (not used).
 */
void control_system_task(void *arg);

/**
 * @brief Hands a target pose over to the position controller of the active mode (called by the sequencer).
 * P05: robot pose [x, y, phi]; P06: TCP position [x, y], phi is ignored.
 * @param xi_d Target in the global frame [x, y, phi] [m, m, rad].
 */
void control_system_set_target(const float xi_d[3]);

/**
 * @brief Checks if the position controller of the active mode has reached its target.
 * @return true if the target is reached (always true in modes without position control).
 */
bool control_system_is_target_reached(void);

/**
 * @brief Aborts the motion of the position controller of the active mode.
 */
void control_system_abort_target(void);

