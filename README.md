# Mobiler Ausbildungsroboter ESP32

[![Deploy Doxygen Docs](https://github.com/robotics-ost/met3_r_template/actions/workflows/pages/pages-build-deployment/badge.svg)](https://github.com/robotics-ost/met3_r_template/actions/workflows/pages/pages-build-deployment)&emsp;
[![Create Release on Tag](https://github.com/robotics-ost/met3_r_template/actions/workflows/create_release_on_tag.yml/badge.svg)](https://github.com/robotics-ost/met3_r_template/actions/workflows/create_release_on_tag.yml)&emsp;
[![Docs HUB](https://img.shields.io/badge/Read_the-Docs-1d70b8?style=flat-square&logo=readthedocs)](https://robotics-ost.github.io/met3_r_template/)

This repo serves as a template for the MeT3_R practica. It contains the starter code to programm a mobile differential-drive robot educational platform built on the **Waveshare General Driver for Robots (ESP32-WROOM-32UE)** with **ESP-IDF** and **PlatformIO**.

## MeT3_R Praktika – Lösung Kerem Yilmaz

Alle sechs Praktika laufen in derselben Firmware. Welches Praktikum aktiv ist, wählt die Konstante `CONTROL_MODE` in `include/config.h` (danach neu flashen). Jeder Stand ist zusätzlich mit einem Git-Tag `P01` … `P06` markiert.

| Praktikum | `CONTROL_MODE` | Was läuft | Wichtigste Dateien |
|---|---|---|---|
| P01 | `CONTROL_MODE_P01_TEST_SIGNAL` | Encoderwinkel alle 100 ms senden (im GUI als „q left/right“ in rad), Testspannung sin/Dreieck | `lib/control_system/src/control_system.c` |
| P02 | `CONTROL_MODE_P02_FOLLOW` | Rechtes Rad folgt dem linken (PD-Positionsregler) | `motor_model.c`, `pd_controller.c` |
| P03.1 | `CONTROL_MODE_P03_STEER_BY_WIRE` | Beide Räder folgen sich gegenseitig | `pd_controller.c` (dim = 2) |
| P03.2 | `CONTROL_MODE_P03_VELOCITY` | Linkes Rad = Sollgeschwindigkeit rechts (PI-Regler) | `pi_controller.c` |
| P04.1 | `CONTROL_MODE_P04_ODOMETRY` | Vorwärtskinematik und Odometrie, Roboter von Hand schieben | `kinematics.c` |
| P04.2 | `CONTROL_MODE_P04_INV_KIN` | Rückwärtskinematik, Testgeschwindigkeit `P04_TEST_V` / `P04_TEST_OMEGA` | `kinematics.c` |
| P05 | `CONTROL_MODE_P05_POSITION` | Sollpose über „Move to“ im Web-GUI anfahren (Algorithmus 3.3, k1–k3) | `position_controller_diff_drive.c`, `sequencer.c` |
| P06 | `CONTROL_MODE_P06_TCP` | TCP (10 cm vor der Radachse) auf Sollposition über „Move to“ | `tcp_kinematics.c`, `position_controller_tcp.c` |

**Regelkette (ab P05):** Odometrie → Positionsregler → Rückwärtskinematik → PI-Geschwindigkeitsregler → Motor-Modell → Motorspannung.

**Parameter:** Motor Faulhaber 2619 S 006 SR, Getriebe 33:1, Rad Ø 80 mm, Radabstand 155 mm, Masse ca. 1 kg. Die Reglerparameter folgen aus dem Regeltakt (5 ms): ω0 = f / (4.6 · D), D = 0.7. Alle Werte stehen in `include/config.h`.

## Architecture Overview

The core system is designed in four layers (Safety System, Control System, Sequencer, Hardware Abstraction Layer). In addition, the network interface enables the user to interact with the robot via telemetry. Solid lines indicate write operations, while dashed lines stand for read only.

```mermaid
flowchart TB
    subgraph core ["Core System"]
        direction TB
        Safe["Safety System\n(System Monitoring, ensures safe operation)"]
        Ctrl["Control System\n(Kinematics, path planning, motor control)"]
        Seq["Sequencer\n(User defined sequences, exception handling)"]
        HAL["Hardware Abstraction Layer\n(Interface to sensors and actuators)"]
    end

    subgraph network ["Network"]
        direction TB
        UDP["UDP Interface\n(Bidirectional communication between ESP32 and host PC)"]
    end

    Safe -.->|"Safety\nLevel"| Seq
    Safe -->|"Enable/Disable\nControl System\nComponents"| Ctrl
    Safe -.->|"Safety\nLevel"| Ctrl
    Safe -->|"Enable/Disable\nHardware\nComponents"| HAL
    Safe -.->|"Safety\nLevel"| UDP

    Seq -->|"Trigger\nSafety Event"| Safe
    Seq -->|"Set\nTarget"| Ctrl
    Seq -.->|"Queued\nSteps"| UDP

    Ctrl -.->|"System\nState"| Seq
    Ctrl -->|"Trigger\nSafety Event"| Safe
    Ctrl -->|"Actuator\nSetpoints"| HAL
    Ctrl -.->|"System\nState"| UDP

    HAL -.->|"Sensor\nValues"| Ctrl
    HAL -.->|"Sensor\nValues"| Seq
    HAL -.->|"Sensor\nValues"| Safe

    UDP -->|"Trigger\nSafety Event"| Safe
    UDP -->|"Queue\nSteps"| Seq
```

| Layer | Target Core | Priority |
|---|---|---|
| **Sequencer** | Core 0 | Non RT (~50-100 Hz) |
| **Control System** | Core 1 | Hard RT (~500-1000 Hz) |
| **Safety System** | Core 1 | Hard RT (500-1000 Hz) |
| **HAL** | Core 0 | Direct Register Access |
| **UDP Telemetry** | Core 0 | Non RT (50 Hz) |

### UDP telemetry

The UDP telemetry library provides:

- WiFi STA connection to a router
- UDP socket for bidirectional communication
- Batched telemetry packets (20 samples/batch, ~50 Hz send rate) containing safety and control samples, as well as sequencer steps
- Incoming command handling (HELLO registration, GOODBYE unregistration, commands)

### Hardware Abstraction Layer (HAL)

The HAL controls the physical hardware:

- **Motor Driver** — TB6612FNG via PWM; per-motor voltage control with direction, INA219 bus voltage monitoring
- **Encoder Driver** — ESP-IDF PCNT quadrature encoding; 2 encoders with configurable transmission ratio

### Safety System
The safety system provides a hierarchical state machine with event-driven transitions via FreeRTOS queues, task registration for coordinated shutdown, and automatic motor disable on emergency.

### Control System

The control system provides a main control task that allows to add a custom control logic.

### Sequencer
The sequencer is implemented as a doubly linked list that can store a sequence of steps. Currently only a wait step is implemented as an example.

## Build & Run

### Prerequisites

- [PlatformIO](https://platformio.org/) installed in VS Code (or CLI)
- ESP-IDF components included with PlatformIO

### Commands

Use the PlatformIO's `Build`, `Upload`, `Test` and `Serial Monitor` commands available in the command palette to build and run the application.

## Configuration

Some constants are used from different components of the system. In order to avoid constants from drifting apart, all the configurabel constants are gathered in `include/config.h` and the `main_app()` method in `src\main.c` is responsible to hand them over to the individual components during their initialisation. On the other hand, each component should accept a config struct during initialisation.

Therefore, to change the configuration, edit `include/config.h` accordingly and make sure that the `main_app()` methods correctly uses them to fill the config structs of the individual components.

### WIFI Configuration

The wifi SSID and password are stored in the file `include/wifi_secrets.h`. This file is listed in the `.gitignore` file to prevent it from being accidentally leaked when changes are committed to GitHub. Therefore, it must be created manually after cloning the repository, containing the following:

```c
#pragma once

#define UPD_INTERFACE_WIFI_SSID "XXX" /**< WiFi SSID for UDP interface */
#define UPD_INTERFACE_WIFI_PASS "XXX" /**< WiFi password for UDP interface */

```

> **Note:** All configuration parameters are baked into the binary. Any change requires a full reflash.
