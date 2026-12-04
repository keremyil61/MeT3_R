/**
 * @file main.c
 * @brief Main application entry point.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include <nvs_flash.h>
#include <driver/i2c_master.h>
#include <soc/clk_tree_defs.h>
#include <esp_log.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "udp_interface.h"
#include "safety_system.h"
#include "control_system.h"
#include "sequencer.h"

#include "config.h"
#include "wifi_secrets.h"

static const char *TAG = "Main Application"; /**< Tag for logging purposes */

/**
 * @brief Application entry point.
 *
 * Initializes system resources and starts system tasks.
 */
void app_main()
{
    /* Initialization */
    ESP_LOGI(TAG, "Starting application initialization...");

    ESP_ERROR_CHECK(nvs_flash_init());

    const safety_system_config_t safety_config = {
        .task_period_ms = SAFETY_SYSTEM_TASK_PERIOD_MS,
        .event_queue_length = SAFETY_SYSTEM_EVENT_QUEUE_LENGTH,
    };
    ESP_ERROR_CHECK(safety_system_init(&safety_config));

    const i2c_master_bus_config_t conf = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&conf, &bus_handle));

    const udp_interface_config_t udp_config = {
        .wifi_ssid = UPD_INTERFACE_WIFI_SSID,
        .wifi_pass = UPD_INTERFACE_WIFI_PASS,
        .hostname = UPD_INTERFACE_HOSTNAME,
        .udp_port = UPD_INTERFACE_UDP_PORT,
        .task_period_ms = UPD_INTERFACE_TASK_PERIOD_MS,
        .telemetry_queue_len = UPD_INTERFACE_TELEMETRY_QUEUE_LEN,
    };
    ESP_ERROR_CHECK(udp_interface_init(&udp_config));

    // Motor parameters, index 0: left motor (A), index 1: right motor (B)
    // static: the motor model only stores a pointer to this array
    static const motor_model_params_t motor_params[2] = {
        {
            .transmission_ratio = MOTOR_MODEL_TRANSMISSION_RATIO,
            .armature_resistance = MOTOR_MODEL_ARMATURE_RESISTANCE,
            .motor_constant = MOTOR_MODEL_MOTOR_CONSTANT,
            .max_torque_intermittent = MOTOR_MODEL_MAX_TORQUE,
            .max_velocity = MOTOR_MODEL_MAX_VELOCITY,
            .invert_direction = MOTOR_MODEL_INVERT_LEFT,
        },
        {
            .transmission_ratio = MOTOR_MODEL_TRANSMISSION_RATIO,
            .armature_resistance = MOTOR_MODEL_ARMATURE_RESISTANCE,
            .motor_constant = MOTOR_MODEL_MOTOR_CONSTANT,
            .max_torque_intermittent = MOTOR_MODEL_MAX_TORQUE,
            .max_velocity = MOTOR_MODEL_MAX_VELOCITY,
            .invert_direction = MOTOR_MODEL_INVERT_RIGHT,
        },
    };

    // Mass matrix for the PD and PI controllers (2x2, one row per wheel, no coupling)
    // P02/P03 on the bench: mass of a free wheel; from P04 on the floor: half the robot mass per wheel
    static const float wheel_mass_matrix[4] = {
        WHEEL_MASS, 0.0f,
        0.0f, WHEEL_MASS};

    const control_system_config_t control_config = {
        .control_mode = (control_system_mode_t)CONTROL_MODE,
        .velocity_setpoint_gain = VELOCITY_SETPOINT_GAIN,
        .max_wheel_velocity = WHEEL_MAX_VELOCITY,
        .test_xid_d = {P04_TEST_V, 0.0f, P04_TEST_OMEGA},
        .task_period_ms = CONTROL_SYSTEM_TASK_PERIOD_MS,
        .encoder_config = {
            .enc_A_pulses_per_revolution = ENCODER_DRIVER_ENC_A_PPR,
            .enc_B_pulses_per_revolution = ENCODER_DRIVER_ENC_B_PPR,
        },
        .motor_driver_config = {
            .bus_voltage_update_interval_ms = MOTOR_DRIVER_BUS_VOLTAGE_UPDATE_PERIOD_MS,
            .min_bus_voltage = MOTOR_DRIVER_MIN_BUS_VOLTAGE,
            .motor_A_free_spin = MOTOR_DRIVER_MOTOR_A_FREE_SPIN,
            .motor_B_free_spin = MOTOR_DRIVER_MOTOR_B_FREE_SPIN,
        },
        .motor_model_config = {
            .dt = CONTROL_SYSTEM_TASK_PERIOD_S,
            .params = motor_params,
            .nr_of_motors = 2,
        },
        .pd_config = {
            .dt = CONTROL_SYSTEM_TASK_PERIOD_S,
            .kp = PD_CONTROLLER_KP,
            .kd = PD_CONTROLLER_KD,
            .M = wheel_mass_matrix,
            .dim = 2,
        },
        .kinematics_config = {
            .dt = CONTROL_SYSTEM_TASK_PERIOD_S,
            .wheel_distance = ROBOT_WHEEL_DISTANCE,
        },
        .position_controller_config = {
            .k1 = POSITION_CONTROLLER_K1,
            .k2 = POSITION_CONTROLLER_K2,
            .k3 = POSITION_CONTROLLER_K3,
            .position_tolerance = POSITION_CONTROLLER_POSITION_TOLERANCE,
            .orientation_tolerance = POSITION_CONTROLLER_ORIENTATION_TOLERANCE,
            .max_linear_velocity_x = POSITION_CONTROLLER_MAX_V,
            .max_angular_velocity = POSITION_CONTROLLER_MAX_OMEGA,
        },
        .tcp_kinematics_config = {
            .r_tcp_x = TCP_R_X,
            .r_tcp_y = TCP_R_Y,
        },
        .position_controller_tcp_config = {
            .kp = TCP_CONTROLLER_KP,
            .max_velocity = TCP_CONTROLLER_MAX_V,
            .max_angular_velocity = TCP_CONTROLLER_MAX_OMEGA,
            .position_tolerance = TCP_CONTROLLER_TOLERANCE,
        },
        .pi_config = {
            .dt = CONTROL_SYSTEM_TASK_PERIOD_S,
            .kp = PI_CONTROLLER_KP,
            .ki = PI_CONTROLLER_KI,
            .integral_limit = PI_CONTROLLER_INTEGRAL_LIMIT,
            .M = wheel_mass_matrix,
            .dim = 2,
        },
    };
    ESP_ERROR_CHECK(control_system_init(&control_config));

    sequencer_config_t sequencer_config = {
        .task_period_ms = SEQUENCER_TASK_PERIOD_MS,
    };
    ESP_ERROR_CHECK(sequencer_init(&sequencer_config));

    ESP_LOGI(TAG, "Initialization complete. Starting tasks...");

    /* Core 1: high-priority real time tasks (safety, control)
     * Core 0: low-priority tasks (network, sequencer) */
    xTaskCreatePinnedToCore(safety_system_task, "safety_system", 2048, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(control_system_task, "control_system", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(udp_interface_task, "udp_interface_task", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(update_bus_voltage_task, "update_bus_voltage_task", 2048, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(sequencer_task, "sequencer_task", 4096, NULL, 3, NULL, 0);

    safety_system_register_event(SE_SYSTEM_INITIALIZED);
    ESP_LOGI(TAG, "Application started.");
}
