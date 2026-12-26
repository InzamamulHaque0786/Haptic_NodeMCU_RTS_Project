# Real-Time Haptic Navigation Wearable for the Visually Impaired

![Platform](https://img.shields.io/badge/Platform-ESP8266%20NodeMCU%20v2-blue)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20(SDK%20v1.5)-green)
![Build](https://img.shields.io/badge/Build-PlatformIO-orange)
![Language](https://img.shields.io/badge/Language-C-lightgrey)

A deterministic, priority-driven **Real-Time Systems (RTS)** firmware implementation on the **ESP8266 NodeMCU** using native **FreeRTOS** (`esp8266-rtos-sdk`). The system monitors proximity thresholds in real time, preempts lower-priority tasks on hardware interrupts, and drives a progressive 3-stage haptic LED indicator array with microsecond latency tracking.

---

## Live Demo & Hardware Links

* **YouTube Hardware Demo Video:** [Watch Live Demonstration](https://youtube.com/shorts/dNw4gUoZmBA?si=sxaiqY1wp2J2HLbh)
* **Complete Breadboard Wiring Photo:** [View Circuit Setup](https://drive.google.com/file/d/1Us1n4PNuXz0V1y4WVQzjDuzSlu-xylLE/view?usp=drivesdk)


---

## How the Project Works

In wearable assistive devices or automotive collision-avoidance modules, haptic alerts must respond deterministically without being delayed by background logging or periodic polling. This project models a **3-intensity haptic feedback actuator** (represented by 3 green LEDs) across **5 distance safety zones**:

1. **Deterministic Periodic Sensing (`vSensorTask` — Priority 3):**
   Runs strictly every **50 ms (20 Hz)** using `vTaskDelayUntil()` to eliminate timing drift. It reads two active-low input lines (`D1` and `D2`) representing quantized proximity thresholds (`150 cm`, `80 cm`, `40 cm`, and `15 cm`) and enqueues timestamped `SensorMsg_t` packets into `xDistanceQueue`.
2. **Hardware Interrupt Preemption (`onEmergencyISR` — Falling Edge on `D3`):**
   Attached to `D3` (`GPIO0` / onboard `FLASH` button) with 50 ms software debouncing. When triggered, it bypasses standard queue ordering via `xQueueSendToFrontFromISR()` and invokes `portEND_SWITCHING_ISR()` to immediately wake the highest-priority task for an emergency collision alert (`5 cm`).
3. **Event-Driven Haptic Actuation (`vHapticTask` — Priority 4, Highest):**
   Blocks on `xDistanceQueue` with zero CPU polling overhead. Upon receiving an event, it drives the 3 output LEDs via direct hardware GPIO registers (`GPIO_ENABLE_W1TS_ADDRESS`, `GPIO_OUT_W1TS_ADDRESS`, `GPIO_OUT_W1TC_ADDRESS`), holds emergency alerts for **500 ms**, computes end-to-end response latency in microseconds using `system_get_time()`, and updates shared state protected by `xStateMutex`.
4. **Mutex-Synchronized Telemetry (`vTelemetryTask` — Priority 1, Lowest):**
   Executes every **1000 ms** via `vTaskDelay()`. It acquires `xStateMutex` to safely read `sharedDistance` and `sharedZone` without race conditions and prints periodic system health logs over `UART0` (`115200 baud`).

---

## FreeRTOS Task & Synchronization Architecture

```mermaid
flowchart LR
    ISR["onEmergencyISR<br/>(D3 / GPIO0 Falling Edge)"] -- "xQueueSendToFrontFromISR()" --> Q[("xDistanceQueue<br/>(Length: 10)")]
    T2["vSensorTask (Prio 3)<br/>Periodic 50 ms (vTaskDelayUntil)"] -- "xQueueSend()" --> Q
    Q -- "xQueueReceive()" --> T1["vHapticTask (Prio 4 - Highest)<br/>Event-Driven Actuator"]
    T1 -- "Direct Register Write" --> LEDs["3x Haptic LEDs<br/>(D5, D6, D7)"]
    T1 <--> M[("xStateMutex<br/>sharedDistance / sharedZone")]
    M <--> T3["vTelemetryTask (Prio 1 - Lowest)<br/>Periodic 1000 ms"]
    T3 -- "115200 baud" --> UART["UART0 Serial Monitor"]
```

---

## Pin Mapping & Operational Truth Table

### Hardware Connections
* **IOMUX Remapping:** `GPIO14` (`D5`), `GPIO12` (`D6`), and `GPIO13` (`D7`) are explicitly remapped from their default JTAG boot functions (`MTMS`, `MTDI`, `MTCK`) to standard GPIO outputs via `PIN_FUNC_SELECT`.
* **Inputs:** Configured with internal pull-ups enabled (`Open = HIGH / 1`, `GND = LOW / 0`).

| NodeMCU Pin | ESP8266 GPIO | Direction | Role in System |
| :--- | :--- | :--- | :--- |
| **`D1`** | `GPIO5` | Input (Pull-Up) | Distance Zone Bit 1 (Active-LOW) |
| **`D2`** | `GPIO4` | Input (Pull-Up) | Distance Zone Bit 0 (Active-LOW) |
| **`D3`** | `GPIO0` | Input (Pull-Up + ISR) | Emergency Collision Trigger / Onboard `FLASH` Button |
| **`D5`** | `GPIO14` | Output (`220 Ω` → LED 1) | Haptic Stage 1 (`FAR` threshold) |
| **`D6`** | `GPIO12` | Output (`220 Ω` → LED 2) | Haptic Stage 2 (`NEAR` threshold) |
| **`D7`** | `GPIO13` | Output (`220 Ω` → LED 3) | Haptic Stage 3 (`CRITICAL` / `EMERGENCY_ISR` threshold) |

### Verified State Transitions

| `D1` (Bit 1) | `D2` (Bit 0) | `D3` (`FLASH`) | Safety Zone | Simulated Distance | Active LEDs |
| :--- | :--- | :--- | :--- | :---: | :--- |
| `HIGH` (Open) | `HIGH` (Open) | `HIGH` (Open) | **`SAFE`** | `150 cm` | **0/3** (All OFF) |
| `HIGH` (Open) | `LOW` (`GND`) | `HIGH` (Open) | **`FAR`** | `80 cm` | **1/3** (`D5` ON) |
| `LOW` (`GND`) | `HIGH` (Open) | `HIGH` (Open) | **`NEAR`** | `40 cm` | **2/3** (`D5`, `D6` ON) |
| `LOW` (`GND`) | `LOW` (`GND`) | `HIGH` (Open) | **`CRITICAL`** | `15 cm` | **3/3** (`D5`, `D6`, `D7` ON) |
| `ANY` | `ANY` | `LOW` (`GND`) | **`EMERGENCY_ISR`** | `5 cm` | **3/3** (Immediate ISR Preemption) |

---

## Hardware & Software Stack

* **Microcontroller:** NodeMCU v2 / 1.0 (`ESP-12E`, ESP8266EX @ 80 MHz, 80 KB RAM, 4 MB Flash)
* **Circuit Components:** 60-column solderless breadboard, 3× Green LEDs, 3× `220 Ω` current-limiting resistors, DuPont jumper wires
* **RTOS & SDK:** FreeRTOS on Espressif ESP8266 RTOS SDK (`v1.5.0-beta.5`)
* **Toolchain:** PlatformIO Core (`platform-espressif8266 v4.2.1`), Xtensa LX106 GCC (`4.8.2`), `esptool.py`

---
## Build, Flash & Monitor
```bash

# 1. Clone the repository
git clone https://github.com/InzamamulHaque0786/Haptic_NodeMCU_RTS_Project.git
cd Haptic_NodeMCU_RTS_Project

# 2. Set up Python virtual environment and install PlatformIO
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip platformio

# 3. Grant USB serial port permission (Linux, after plugging in NodeMCU)
sudo chmod 666 /dev/ttyUSB0

# 4. Compile and flash firmware to NodeMCU
pio run -t upload

# 5. Open UART0 serial monitor at 115200 baud
pio device monitor -b 115200
```
---

## Author

**Inzamamul Haque**  
M.Tech in Computer Science and Technology (1st Semester)  
Indian Institute of Engineering Science and Technology (IIEST), Shibpur  
Course: Real-Time Systems (RTS)