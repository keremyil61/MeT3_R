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

#define TELEMETRY_PERIOD_MS 100 /**< Period for sending telemetry samples to the host [ms] */

/**
 * @brief Triangle wave with period 1 and range [0, 1] (P01 test signal).
 * triangle(0) = 0, triangle(0.5) = 1, triangle(1) = 0, ...
 * @param x Input value [-]
 * @return Triangle wave value in the range [0, 1]
 */
static float triangle(float x)
{
    const float frac = x - floorf(x);       // Fractional part of x, range [0, 1)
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
    ESP_ERROR_CHECK(motor_model_init(&cfg.motor_model_config));
    ESP_ERROR_CHECK(pd_controller_init(&cfg.pd_config));
    ESP_ERROR_CHECK(pi_controller_init(&cfg.pi_config));
    ESP_ERROR_CHECK(kinematics_init(&cfg.kinematics_config));
    ESP_ERROR_CHECK(position_controller_init(&cfg.position_controller_config));
    ESP_ERROR_CHECK(tcp_kinematics_init(&cfg.tcp_kinematics_config));
    ESP_ERROR_CHECK(position_controller_tcp_init(&cfg.position_controller_tcp_config));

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
    float shaft_angles[2] = {0.0f, 0.0f}; // Motor shaft angles from the encoders [rad]
    float q[2] = {0.0f, 0.0f};            // Joint positions (wheel travel) [m], index 0: left (A), 1: right (B)
    float qd[2] = {0.0f, 0.0f};           // Joint velocities [m/s]
    float Q[2] = {0.0f, 0.0f};            // Forces at the wheels [N]
    float U[2] = {0.0f, 0.0f};            // Motor voltages [V]
    float xi[3] = {0.0f, 0.0f, 0.0f};     // Robot pose in the global frame [x, y, phi] [m, m, rad] (odometry)
    float xid[3] = {0.0f, 0.0f, 0.0f};    // Robot velocity in the global frame [m/s, m/s, rad/s]
    TickType_t last_wake = xTaskGetTickCount();

    // Number of control cycles between two telemetry samples (100 ms / 5 ms = 20)
    const uint32_t telemetry_cycles = TELEMETRY_PERIOD_MS / cfg.task_period_ms;
    uint32_t cycle_counter = 0;
    safety_level_t previous_level = SL_OFF; // Safety level of the previous cycle (for the integrator reset)

    while (!safety_system_is_shutting_down())
    {
        // 1. Read the sensors and calculate the joint positions and velocities
        encoder_driver_get_angles(shaft_angles);
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);

        // Forward kinematics and odometry: wheel velocities -> robot velocity -> pose (P04)
        kinematics_calc_fw_kin_odom(qd, xi, xid);

        // TCP position in the global frame (P06)
        float r_tcp[2];
        tcp_kinematics_calc_position(xi, r_tcp);

        // 2. Integrator of the PI controller: only active while the motors are enabled (SL_ACTIVE)
        const safety_level_t level = safety_system_get_level();
        if (level == SL_ACTIVE)
        {
            if (previous_level != SL_ACTIVE)
            {
                pi_controller_reset_integrator();  // Start without an old error -> no jerk
                pi_controller_enable_integrator();
            }
        }
        else
        {
            pi_controller_disable_integrator(); // Motors disabled -> error would only wind up
        }
        previous_level = level;

        // 3. Controller of the selected exercise -> forces Q at the wheels
        bool left_is_setpoint_wheel = false; // Left wheel only gives the setpoint and is not driven
        switch (cfg.control_mode)
        {
        case CONTROL_SYSTEM_MODE_P02_FOLLOW:
        {
            // P02: the right wheel follows the position of the left wheel (left wheel: e = 0 -> Q = 0)
            const float q_d[2] = {q[0], q[0]};
            pd_controller_calc_Q(q, q_d, Q);
            left_is_setpoint_wheel = true;
            break;
        }
        case CONTROL_SYSTEM_MODE_P03_STEER_BY_WIRE:
        {
            // P03.1: each wheel follows the position of the other wheel: q_d = [0 1; 1 0] * q
            const float q_d[2] = {q[1], q[0]};
            pd_controller_calc_Q(q, q_d, Q);
            break;
        }
        case CONTROL_SYSTEM_MODE_P03_VELOCITY:
        {
            // P03.2: position of the left wheel = velocity setpoint of the right wheel
            // One revolution of the left wheel = maximum velocity, beyond that the setpoint is limited
            float qd_d_right = cfg.velocity_setpoint_gain * q[0];
            qd_d_right = fmaxf(-cfg.max_wheel_velocity, fminf(qd_d_right, cfg.max_wheel_velocity));
            const float qd_d[2] = {qd[0], qd_d_right};
            pi_controller_calc_Q(qd, qd_d, Q);
            left_is_setpoint_wheel = true;
            break;
        }
        case CONTROL_SYSTEM_MODE_P04_INV_KIN:
        {
            // P04.2: test velocity -> inverse kinematics -> wheel velocities -> PI controller
            float qd_d[2];
            kinematics_calc_inv_kin(cfg.test_xid_d, qd_d);
            pi_controller_calc_Q(qd, qd_d, Q);
            break;
        }
        case CONTROL_SYSTEM_MODE_P05_POSITION:
        {
            // P05: pose from odometry -> position controller -> robot velocity
            //      -> inverse kinematics -> wheel velocities -> PI controller
            float xid_d[3];
            float qd_d[2];
            position_controller_run(xi, xid_d);
            kinematics_calc_inv_kin(xid_d, qd_d);
            pi_controller_calc_Q(qd, qd_d, Q);
            break;
        }
        case CONTROL_SYSTEM_MODE_P06_TCP:
        {
            // P06: TCP position -> TCP position controller -> TCP velocity (robot frame)
            //      -> inverse TCP kinematics -> robot velocity -> inverse kinematics -> PI controller
            float v_tcp_R[2];
            float xid_d[3];
            float qd_d[2];
            position_controller_tcp_run(r_tcp, xi[2], v_tcp_R);
            tcp_kinematics_calc_inv_kin(v_tcp_R, xid_d);

            // Limit the rotational velocity: scale the whole velocity, so the TCP keeps its direction
            const float omega_max = cfg.position_controller_tcp_config.max_angular_velocity;
            if (fabsf(xid_d[2]) > omega_max)
            {
                const float scale = omega_max / fabsf(xid_d[2]);
                xid_d[0] *= scale;
                xid_d[2] *= scale;
            }

            kinematics_calc_inv_kin(xid_d, qd_d);
            pi_controller_calc_Q(qd, qd_d, Q);
            break;
        }
        case CONTROL_SYSTEM_MODE_P04_ODOMETRY: // P04.1: robot is pushed by hand, no force
        default:
            Q[0] = 0.0f;
            Q[1] = 0.0f;
            break;
        }

        // Motor model: force and velocity -> voltage
        motor_model_calc_voltage(Q, qd, U);
        if (cfg.control_mode == CONTROL_SYSTEM_MODE_P01_TEST_SIGNAL)
        {
            // P01 task 1.4: test voltages without motor model
            //   U_L = sin(0.2 * pi * t)          -> sine, amplitude 1 V, period 10 s
            //   U_R = 2 * triangle(0.5 * t) - 1  -> triangle, range [-1, 1] V, period 2 s
            // The motors only turn in SL_ACTIVE (the safety system disables them otherwise)
            const float t = (float)cycle_counter * (float)cfg.task_period_ms / 1000.0f; // Time since start [s]
            U[0] = sinf(0.2f * (float)M_PI * t);
            U[1] = 2.0f * triangle(0.5f * t) - 1.0f;
        }
        if (left_is_setpoint_wheel)
        {
            U[0] = 0.0f; // Left motor is in free spin (see config.h)
        }
        if (cfg.control_mode == CONTROL_SYSTEM_MODE_P04_ODOMETRY)
        {
            U[0] = 0.0f; // No back-EMF compensation, otherwise the motors would help pushing
            U[1] = 0.0f;
        }
        motor_driver_set_voltage(U);

        // 4. Every 100 ms: send wheel positions, pose and velocity to the host PC
        if (cycle_counter % telemetry_cycles == 0)
        {
            const float v = cosf(xi[2]) * xid[0] + sinf(xi[2]) * xid[1]; // Translational velocity in the robot frame
            if (cfg.control_mode == CONTROL_SYSTEM_MODE_P01_TEST_SIGNAL)
            {
                // P01 task 1.3: send the raw encoder angles of the motor shafts [rad] (shown as "q left/right")
                udp_interface_add_control_sample(shaft_angles, xi, v, xid[2]);
            }
            else if (cfg.control_mode == CONTROL_SYSTEM_MODE_P06_TCP)
            {
                // P06: plot the TCP position instead of the robot position (phi stays the robot orientation)
                const float xi_tcp[3] = {r_tcp[0], r_tcp[1], xi[2]};
                udp_interface_add_control_sample(q, xi_tcp, v, xid[2]);
            }
            else
            {
                udp_interface_add_control_sample(q, xi, v, xid[2]);
            }
        }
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

void control_system_set_target(const float xi_d[3])
{
    if (cfg.control_mode == CONTROL_SYSTEM_MODE_P06_TCP)
    {
        position_controller_tcp_set_target(xi_d); // Only x and y are used
    }
    else
    {
        position_controller_set_target(xi_d);
    }
}

bool control_system_is_target_reached(void)
{
    if (cfg.control_mode == CONTROL_SYSTEM_MODE_P06_TCP)
    {
        return position_controller_tcp_is_target_reached();
    }
    return position_controller_is_target_reached();
}

void control_system_abort_target(void)
{
    if (cfg.control_mode == CONTROL_SYSTEM_MODE_P06_TCP)
    {
        position_controller_tcp_abort();
    }
    else
    {
        position_controller_abort();
    }
}
