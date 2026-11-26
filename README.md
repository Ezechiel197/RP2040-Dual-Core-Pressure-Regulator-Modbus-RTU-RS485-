# RP2040 Dual-Core Pressure Regulator (Modbus RTU / RS485)

Dual-core embedded pressure regulation system for the **Raspberry Pi Pico (RP2040)** using the **Arduino-Pico** core (`earlephilhower/arduino-pico`). **Core 1** handles Modbus RTU communication over RS485 with an **ICS Schneider IDCT531** pressure sensor and pushes readings via a hardware/software FIFO to **Core 0**, which runs hysteresis control, kick-and-hold PWM valve actuation, and a serial CLI (`SerialCommands`).

## Architecture & Dual-Core Design

* **Core 0 (`setup()` / `loop()`):**
  * Runs the serial command parser (`SerialCommands`, `115200 baud`, delimiter `=`, terminator `\r\n`).
  * Executes `PressureRegulator::update()` with configurable setpoint, hysteresis band, maximum valve switching frequency, and keep-alive watchdog.
  * Drives the valve output (`GP17`) with optional PWM and initial full-power kick (`pwm_delay_period_ms`).
* **Core 1 (`setup1()` / `loop1()`):**
  * Initializes UART0 (`Serial1`, `GP0` TX / `GP1` RX) for an RS485 transceiver/HAT.
  * Auto-discovers sensor serial parameters (`9600`, `38400`, `19200`, `4800` baud; `8N1`, `8O1`, `8E1`; addresses `1..4`) via `IDCT531_PressureSensor::connect()`, converts IEEE-754 float register values, and handles reconnection on repeated read failures.
  * Transfers pressure measurements (`uint32_t` bit-cast `float`) to Core 0 using `rp2040.fifo.push_nb()`.

## Hardware & Pinout

| Signal / Interface | RP2040 Pin / Peripheral | Notes |
| :--- | :--- | :--- |
| RS485 TX (`UART0`) | `GP0` (`Serial1` TX) | Connected to RS485 HAT / transceiver |
| RS485 RX (`UART0`) | `GP1` (`Serial1` RX) | Connected to RS485 HAT / transceiver |
| Valve Control | `GP17` (`VALVE_PIN`) | Digital output or PWM output (`analogWriteFreq`) |
| PC Serial CLI | USB / `Serial` (`115200` baud) | Command interface (`CMD=VAL\r\n`) |
| Built-in LED | `LED_BUILTIN` | Status indicator on Core 0 |

## Control Limits & Default Parameters

* **Setpoint (`P_SET`):** `0.0` to `16.0 bar` (default `0.0 bar`)
* **Hysteresis (`HYSTERESIS`):** `0.001` to `3.0 bar` (default `3.0 bar`)
* **Max. Valve Frequency (`FREQ_LIMIT`):** `0.01` to `10.0 Hz` (default `10.0 Hz`)
* **Keep-Alive Watchdog:** Enabled by default (`4000 ms` timeout); disables regulation/valve if no serial command arrives within the period while the valve is open
* **PWM Actuation:** Enabled by default at `10 kHz` (`DEFAULT_PWM_FREQUENCY`), full-power kick for `20 ms` (`DEFAULT_PWM_DELAY_PERIOD_MS`), hold duty cycle `15 / 255` (`DEFAULT_PWM_DUTY_CYCLE`)
* **Sensor Read Retry Limit:** `10` consecutive failed reads (`MAXIMUM_PRESSURE_SENSOR_READ_ATTEMPTS`) trigger a reconnect attempt

## Serial Command Reference (`115200` baud, `\r\n`)

| Command | Example | Description |
| :--- | :--- | :--- |
| `HELP` | `HELP` | Lists available commands |
| `VERSION?` | `VERSION?` | Prints firmware version, build date, author, Pico W flag, and chip ID |
| `P?` | `P?` | Reads the latest pressure value received from Core 1 |
| `P_SET` / `P_SET?` | `P_SET=2.5` / `P_SET?` | Sets or queries target pressure (bar) |
| `HYSTERESIS` / `HYSTERESIS?` | `HYSTERESIS=0.1` / `HYSTERESIS?` | Sets or queries hysteresis half-band (bar) |
| `FREQ_LIMIT` / `FREQ_LIMIT?` | `FREQ_LIMIT=2.0` / `FREQ_LIMIT?` | Sets or queries maximum valve switching frequency (Hz) |
| `PRS` / `PRS?` | `PRS=1` / `PRS=0` / `PRS?` | Enables or disables automatic pressure regulation |
| `VALVE_MANUAL` / `VALVE_OPEN?` | `VALVE_MANUAL=1` / `VALVE_OPEN?` | Manually opens/closes valve when `PRS=0`; queries valve state |
| `PWM_ENABLED` / `PWM_ENABLED?` | `PWM_ENABLED=1` / `PWM_ENABLED?` | Enables or disables PWM hold mode |
| `PWM_DUTY_CYCLE` / `PWM_DUTY_CYCLE?` | `PWM_DUTY_CYCLE=20` / `PWM_DUTY_CYCLE?` | Sets or queries PWM hold duty cycle (`0`–`255`) |
| `KEEP_ALIVE_ENABLED` / `KEEP_ALIVE_ENABLED?` | `KEEP_ALIVE_ENABLED=1` / `KEEP_ALIVE_ENABLED?` | Enables or disables keep-alive timeout protection |
| `KEEP_ALIVE_PERIOD` / `KEEP_ALIVE_PERIOD?` | `KEEP_ALIVE_PERIOD=4000` / `KEEP_ALIVE_PERIOD?` | Sets or queries keep-alive timeout in milliseconds |
| `P_SENSOR_INFO?` | `P_SENSOR_INFO?` | Currently returns `ERROR NOT IMPLEMENTED` (cross-core FIFO protocol pending) |
| `RESET_SYSTEM` | `RESET_SYSTEM` | Currently returns `ERROR NOT IMPLEMENTED` |

## Project Files

* `pregulator_limits.cpp` — Main dual-core firmware entry point (`setup`/`loop` on Core 0, `setup1`/`loop1` on Core 1) and serial command handlers
* `pregulator.h` / `pregulator.cpp` — `PressureRegulator` class (hysteresis logic, frequency limiting, keep-alive, kick-and-hold PWM, FIFO read)
* `pregulator_limits.h` — Pressure/frequency/hysteresis bounds, PWM defaults, and empirical valve voltage notes
* `IDCT_PressureSensor_API.h` — Register maps, unit lookup, auto-baud/address scan, and `IDCT531_PressureSensor` Modbus client wrapper
* `DFRobot_RTU.h` / `DFRobot_RTU.cpp` — Modbus RTU frame builder, CRC-16 generator, receiver/parser, and optional `DE` pin control
* `SerialCommands.h` / `SerialCommands.cpp` — Lightweight serial command tokenizer and linked-list command dispatcher
* `main.cpp` — Standalone `SerialCommands` LED blinking example sketch

## Setup & Usage

1. Install the **Arduino-Pico** board package (`https://github.com/earlephilhower/arduino-pico`) in Arduino IDE or your preferred build environment.
2. Select your **Raspberry Pi Pico** target board and configure `115200` baud for the serial monitor.
3. Ensure `pregulator_limits.cpp` is used as the active entry sketch (note that `main.cpp` also contains a `setup()`/`loop()` definition if both files are compiled together in a single flat sketch folder).
4. Wire the RS485 interface (`GP0`/`GP1`) to the IDCT531 sensor and the valve driver stage to `GP17`, then send `HELP` over serial.

---

## Author
Ezechiel Tonkeme

---

## Picture

<img width="748" height="547" alt="image" src="https://github.com/user-attachments/assets/693487a9-485b-46f0-8837-d14c30e93b7b" />
<img width="560" height="738" alt="image" src="https://github.com/user-attachments/assets/677983da-f83d-4880-9ecf-843ef98606d5" />



