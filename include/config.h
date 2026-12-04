/**
 * @file config.c
 * @brief Configuration constants for the robot system.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 *
 * @warning DO NOT add any other content besides #define statements to this file.
 * This file is intended to be included only in main.c to provide configuration constants.
 * DO NOT include this file in other source files besides main.c.
 *
 * @todo Replace these constants to match your specific robot.
 */

#pragma once

// Operating mode of the control system: select which exercise runs (requires a new upload)
// Values: see control_system_mode_t in control_system.h
#define CONTROL_MODE_P01_TEST_SIGNAL 1              /**< P01: encoders every 100 ms, test voltages sin / triangle */
#define CONTROL_MODE_P02_FOLLOW 2                   /**< P02: right wheel follows the left wheel (PD position control) */
#define CONTROL_MODE_P03_STEER_BY_WIRE 31           /**< P03.1: both wheels follow each other (steer-by-wire) */
#define CONTROL_MODE_P03_VELOCITY 32                /**< P03.2: position of the left wheel = velocity setpoint of the right wheel (PI) */
#define CONTROL_MODE_P04_ODOMETRY 41                /**< P04.1: forward kinematics and odometry, motors without voltage (push by hand) */
#define CONTROL_MODE_P04_INV_KIN 42                 /**< P04.2: inverse kinematics, robot drives with P04_TEST_V / P04_TEST_OMEGA */
#define CONTROL_MODE_P05_POSITION 50                /**< P05: position control in the cartesian space, target pose via MOVE_TO in the web GUI */
#define CONTROL_MODE_P06_TCP 60                     /**< P06: TCP position control, target via MOVE_TO in the web GUI (phi is ignored) */
#define CONTROL_MODE CONTROL_MODE_P06_TCP          /**< Active mode */

// Test velocities for P04.2 (robot frame): test 1 straight ahead, test 2 rotation on the spot
#define P04_TEST_V 0.0f    /**< Translational velocity [m/s] */
#define P04_TEST_OMEGA 1.0f /**< Rotational velocity [rad/s] */

// Safety system configuration constants
#define SAFETY_SYSTEM_TASK_PERIOD_MS 1     /**< Safety system task period [ms] */
#define SAFETY_SYSTEM_EVENT_QUEUE_LENGTH 3 /**< Safety system event queue length [-] */

// I2C master configuration constants
#define I2C_MASTER_SCL_IO 33 /**< GPIO pin for I2C master SCL */
#define I2C_MASTER_SDA_IO 32 /**< GPIO pin for I2C master SDA */

// UPD interface configuration constants
#define UPD_INTERFACE_HOSTNAME "robot_kerem"     /**< Hostname for the ESP32 on the network */
#define UPD_INTERFACE_UDP_PORT 3333          /**< UDP port for communication */
#define UPD_INTERFACE_TASK_PERIOD_MS 20      /**< Network task period [ms] */
#define UPD_INTERFACE_TELEMETRY_QUEUE_LEN 64 /**< Length of the telemetry queue [-] */

// Encoder driver configuration constants
#define ENCODER_DRIVER_ENC_A_PPR 16.0f /**< Encoder A pulses per revolution */
#define ENCODER_DRIVER_ENC_B_PPR 16.0f /**< Encoder B pulses per revolution */

// Motor driver configuration constants
#define MOTOR_DRIVER_BUS_VOLTAGE_UPDATE_PERIOD_MS 10000 /**< Bus voltage update period [ms] */
#define MOTOR_DRIVER_MIN_BUS_VOLTAGE 5.0f               /**< Minimum bus voltage [V] */
#define MOTOR_DRIVER_MOTOR_A_FREE_SPIN (CONTROL_MODE == CONTROL_MODE_P02_FOLLOW || CONTROL_MODE == CONTROL_MODE_P03_VELOCITY) /**< Motor A free spin: only when the left wheel is the setpoint wheel */
#define WHEELS_IN_AIR (CONTROL_MODE < CONTROL_MODE_P04_ODOMETRY)                                                          /**< P02/P03 are tested on the bench, from P04 on the robot drives on the floor */
#define MOTOR_DRIVER_MOTOR_B_FREE_SPIN false            /**< Motor B free spin configuration */

// Motor model configuration constants (P02)
// Motor: Faulhaber 2619 S 006 SR with gearhead 33:1 and encoder IE2-16 (data sheet values, SI units)
#define MOTOR_MODEL_GEAR_RATIO 33.0f                                                       /**< Gear ratio motor shaft : wheel [-] */
#define MOTOR_MODEL_WHEEL_RADIUS 0.040f                                                    /**< Wheel radius [m] (diameter 80 mm) */
#define MOTOR_MODEL_TRANSMISSION_RATIO (MOTOR_MODEL_GEAR_RATIO / MOTOR_MODEL_WHEEL_RADIUS) /**< Motor shaft angle per wheel travel [1/m] = 825 1/m */
#define MOTOR_MODEL_ARMATURE_RESISTANCE 8.2f                                               /**< Terminal resistance [Ohm] */
#define MOTOR_MODEL_MOTOR_CONSTANT 8.59e-3f                                                /**< Torque constant [Nm/A] (8.59 mNm/A) */
#define MOTOR_MODEL_MAX_TORQUE (0.100f / MOTOR_MODEL_GEAR_RATIO)                           /**< Max. intermittent torque at the motor shaft [Nm] (100 mNm at the gearhead output / 33) */
#define MOTOR_MODEL_MAX_VELOCITY (6600.0f * 2.0f * 3.14159265f / 60.0f)                    /**< No-load speed of the motor shaft [rad/s] (6600 rpm) */
#define MOTOR_MODEL_INVERT_LEFT true                                                       /**< Invert direction of the left motor (A): mounted mirrored */
#define MOTOR_MODEL_INVERT_RIGHT false                                                     /**< Invert direction of the right motor (B) */

// Robot configuration constants
#define ROBOT_MASS 1.0f                          /**< Total mass of the robot [kg] (weighed, approx.) */
#define ROBOT_MASS_PER_WHEEL (ROBOT_MASS / 2.0f) /**< Mass carried by one wheel [kg] */
#define ROBOT_WHEEL_DISTANCE 0.155f              /**< Distance between the wheel centres [m] (145 mm inside + 10 mm wheel width) */

// Effective mass of one wheel turning freely in the air (P02/P03 tests on the bench)
// Rotor inertia reflected to the wheel: m = J * i^2 = 6.8e-8 kgm^2 * 825^2 1/m^2 = 0.046 kg, plus approx. 0.02 kg for wheel and gearhead
#define MOTOR_MODEL_ROTOR_INERTIA 6.8e-8f                                                                         /**< Rotor inertia [kg*m^2] (0.68 gcm^2) */
#define WHEEL_MASS_IN_AIR (MOTOR_MODEL_ROTOR_INERTIA * MOTOR_MODEL_TRANSMISSION_RATIO * MOTOR_MODEL_TRANSMISSION_RATIO + 0.02f) /**< Effective mass of a free wheel [kg], approx. 0.066 kg */
#define WHEEL_MASS_ON_FLOOR (ROBOT_MASS_PER_WHEEL + WHEEL_MASS_IN_AIR)                                                         /**< Effective mass per wheel when the robot drives [kg], approx. 0.57 kg */
#define WHEEL_MASS (WHEELS_IN_AIR ? WHEEL_MASS_IN_AIR : WHEEL_MASS_ON_FLOOR)                                                    /**< Mass used by the controllers [kg] */

// Controller design (Skript Def. 2.7.5): omega_0 = f_task / (4.6 * D), D = 0.7
#define CONTROLLER_DAMPING 0.7f                                                                    /**< Damping ratio D [-] */
#define CONTROLLER_OMEGA_0 ((1000.0f / CONTROL_SYSTEM_TASK_PERIOD_MS) / (4.6f * CONTROLLER_DAMPING)) /**< Natural frequency [rad/s], 62.1 rad/s at 5 ms */

// PD position controller configuration constants (P02), cascaded kinematic form
#define PD_CONTROLLER_KP (CONTROLLER_OMEGA_0 / (2.0f * CONTROLLER_DAMPING)) /**< kp = omega_0 / (2 D) = 44.4 [1/s] */
#define PD_CONTROLLER_KD (2.0f * CONTROLLER_DAMPING * CONTROLLER_OMEGA_0)  /**< kd = 2 D omega_0 = 87.0 [1/s] */

// PI velocity controller configuration constants (P03), kinematic form
#define PI_CONTROLLER_KP (2.0f * CONTROLLER_DAMPING * CONTROLLER_OMEGA_0) /**< kp = 2 D omega_0 = 87.0 [1/s] */
#define PI_CONTROLLER_KI (CONTROLLER_OMEGA_0 * CONTROLLER_OMEGA_0)        /**< ki = omega_0^2 = 3858 [1/s^2] */
#define WHEEL_MAX_FORCE (0.100f / MOTOR_MODEL_WHEEL_RADIUS)                /**< Max. intermittent force at the wheel [N] (100 mNm / r = 2.5 N) */
#define PI_CONTROLLER_INTEGRAL_LIMIT (WHEEL_MAX_FORCE / (WHEEL_MASS * PI_CONTROLLER_KI)) /**< Integral limit [m]: the I part alone can just reach the max. force */

// Position controller for the differential drive (P05), algorithm 3.3 in the script
#define POSITION_CONTROLLER_K1 0.5f                     /**< k1 > 0: translational velocity [1/s] */
#define POSITION_CONTROLLER_K2 2.0f                     /**< k2 > 0: rotational velocity [1/s] */
#define POSITION_CONTROLLER_K3 1.0f                     /**< k3 > 0: approach manoeuvre for the target orientation [-] */
#define POSITION_CONTROLLER_POSITION_TOLERANCE 0.01f    /**< Target position reached within [m] */
#define POSITION_CONTROLLER_ORIENTATION_TOLERANCE 0.05f /**< Target orientation reached within [rad] (approx. 3 deg) */
#define POSITION_CONTROLLER_MAX_V 0.20f                 /**< Max. translational velocity [m/s] */
#define POSITION_CONTROLLER_MAX_OMEGA 2.0f              /**< Max. rotational velocity [rad/s] */

// End effector (TCP) for P06: point 10 cm in front of the wheel axis
#define TCP_R_X 0.10f                    /**< x position of the TCP in the robot frame [m] (must not be 0) */
#define TCP_R_Y 0.0f                     /**< y position of the TCP in the robot frame [m] */
#define TCP_CONTROLLER_KP 1.0f           /**< Gain of the TCP position controller [1/s], much slower than the inner PI loop */
#define TCP_CONTROLLER_MAX_V 0.15f       /**< Max. TCP velocity [m/s] */
#define TCP_CONTROLLER_MAX_OMEGA 2.0f    /**< Max. rotational velocity of the robot [rad/s] */
#define TCP_CONTROLLER_TOLERANCE 0.01f   /**< Target reached within [m] */

// Velocity setpoint (P03.2): one revolution of the setpoint wheel = maximum velocity
#define WHEEL_MAX_VELOCITY (MOTOR_MODEL_MAX_VELOCITY / MOTOR_MODEL_TRANSMISSION_RATIO)                          /**< Max. wheel velocity [m/s] (approx. 0.84 m/s) */
#define VELOCITY_SETPOINT_GAIN (WHEEL_MAX_VELOCITY / (2.0f * 3.14159265f * MOTOR_MODEL_WHEEL_RADIUS))          /**< Velocity setpoint per setpoint wheel travel [1/s] */

// Control system configuration constants
#define CONTROL_SYSTEM_TASK_PERIOD_MS 5                                               /**< Control system task period [ms] */
#define CONTROL_SYSTEM_TASK_PERIOD_S ((float)CONTROL_SYSTEM_TASK_PERIOD_MS / 1000.0f) /**< Control system task period [s] */

// Sequencer configuration constants
#define SEQUENCER_TASK_PERIOD_MS 100 /**< Sequencer task period [ms] */
