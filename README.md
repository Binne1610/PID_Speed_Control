# PID_Speed_Control — BLDC Motor Speed Control and LabVIEW Monitoring

[![MCU](https://img.shields.io/badge/MCU-ESP32-E7352C)](#ii-hardware-design)
[![Language](https://img.shields.io/badge/Language-C%2FC%2B%2B-00599C)](#iii-software-design)
[![Interface](https://img.shields.io/badge/HMI-LabVIEW%20over%20UART-FFB400)](#34-labview-interface)
[![Sampling](https://img.shields.io/badge/Sampling-50%20ms-2EA44F)](#specifications)

Closed-loop **speed controller for a BLDC hub motor** on **ESP32**, with a **LabVIEW** interface for tuning, monitoring and response testing. Speed is measured from the motor's Hall sensors with a pulse-period method, regulated by a PID loop every 50 ms, and commanded to the motor driver as an analog throttle voltage. Built for one wheel of a **Mars Rover 6x6 model**.

> **Scope:** this project covers speed measurement and the speed control loop. There is **no current loop** and **no active braking** (see [Limitations](#vi-limitations-and-known-issues)). The communication protocol between ESP32 and PC is only described at the level needed to use the interface.

**Contents:** [Demo](#demo) · [Specifications](#specifications) · [I. Overall system design](#i-overall-system-design) · [II. Hardware design](#ii-hardware-design) · [III. Software design](#iii-software-design) · [IV. Getting started](#iv-getting-started) · [V. Verification](#v-verification) · [VI. Limitations](#vi-limitations-and-known-issues) · [VII. Future improvements](#vii-future-improvements)

---

## Demo

| LabVIEW interface | Built circuit |
| --- | --- |
| [![LabVIEW user interface](docs/images/fig-4-2-11.png)](docs/images/fig-4-2-11.png) | [![Soldered circuit on perforated board](docs/images/fig-5-2.png)](docs/images/fig-5-2.png) |

---

## Specifications

| Item | Value |
| --- | --- |
| Controller | ESP32 |
| PC link | UART, LabVIEW HMI |
| Sampling, PID and PC update period | 50 ms |
| Speed measurement | Pulse-period method on both edges of the multiplied Hall signal |
| Pulses per revolution (`Ne`) | 90 (30 poles × 3 from the pulse multiplier) |
| Throttle output | 20 kHz, 10-bit PWM (`0–1023`), level-shifted to 0–5 V, low-pass filtered and buffered to an analog voltage |
| Lowest measurable speed | 13.8 rpm (limited by the 50 ms window) |
| Tuned gains (working range around 150 rpm) | Kp = 0.7, Ki = 0.2, Kd = 0.14 |
| Operating modes | Slider step (PID 1, pin 27), waveform tracking (PID 2, pin 23), direct open-loop throttle (pin 25) |

**Reference documents**

- Full project report (Vietnamese): `docs/` *(add the exported PDF here)*

---

## I. Overall system design

### 1.1 Overall layout

[![Overall layout](docs/images/fig-3-1-1.png)](docs/images/fig-3-1-1.png)

*Figure 1. Overall layout from the LabVIEW interface to the motor.*

- **PC ↔ ESP32:** two-way link. Kp, Ki, Kd and the set speed ω* go down; measured speed ωm and PID terms come back.
- **Hall sensors → pulse multiplier → level shifter → ESP32:** the three Hall lines (A, B, C) feed the pulse multiplier, whose 0–5 V output is shifted to 0–3.3 V before the ESP32 input pin.
- **ESP32 → PWM/DC circuit → motor driver:** the PWM pin drives the PWM/DC circuit, which produces the throttle voltage `Uga` for the driver's throttle input.
- **Motor driver → motor:** three phases A, B, C.
- **Voltage feedback:** `Uga` is also read back through a level shifter by the ESP32 ADC for monitoring.

### 1.2 Principle schematic

[![Principle schematic](docs/images/fig-3-2-1.png)](docs/images/fig-3-2-1.png)

*Figure 2. Closed-loop structure: controller, signal processor, actuator, and the feedback signals.*

### 1.3 Control principle

[![Control principle diagram](docs/images/fig-3-3-1.png)](docs/images/fig-3-3-1.png)

*Figure 3. The target speed ω\* is compared with the measured speed ωm. The controller outputs a duty cycle, the PWM/DC circuit converts it to `Uga`, and the driver powers the motor. Speed is fed back to the comparison point.*

---

## II. Hardware design

### 2.1 Hardware requirements

| Item | Requirement |
| --- | --- |
| Processor | ESP32 |
| PC link | UART to a LabVIEW application |
| Speed feedback | Motor Hall sensors, passed through a pulse multiplier |
| Actuation | Analog throttle voltage into a BLDC motor driver |
| Voltage monitoring | ADC readback of the throttle voltage, error under 5 % |

### 2.2 Pinout

| Signal | ESP32 pin | Notes |
| --- | --- | --- |
| Pulse input (speed) | `32` | Output of the pulse multiplier after level shifting, external interrupt on both edges |
| PWM, PID 1 (slider mode) | `27` | Used when `SetSpeed > 0` |
| PWM, PID 2 (waveform mode) | `23` | Used when `SetSpeed = 0` (waveform from LabVIEW) |
| PWM, direct throttle | `25` | Open-loop, LabVIEW sends 0–1023 |
| Throttle readback | `35` | `ADC1_CHANNEL_7` (12-bit, `0–3.3 V`) for throttle voltage monitoring |
| Cycle debug toggle | `14` | Toggles every 50 ms control cycle (`PIN_CYCLE`) |
| UART RX debug toggle | `15` | Toggles when a 42-byte packet is received (`PIN_RX`) |
| UART TX debug toggle | `13` | Toggles when telemetry is sent (`PIN_TX`) |

### 2.3 PWM/DC circuit

[![PWM/DC circuit](docs/images/fig-4-1-1.png)](docs/images/fig-4-1-1.png)

*Figure 4. PWM/DC circuit.*

A 3.3 V, 20 kHz (10-bit) PWM from the ESP32 passes through a transistor stage that raises the swing to 0–5 V, then a low-pass filter that keeps only the average value, then a buffer so the driver input does not load the filter.

### 2.4 Pulse multiplier circuit

[![Pulse multiplier circuit](docs/images/fig-4-1-2.png)](docs/images/fig-4-1-2.png)
[![Simulated output in Proteus](docs/images/fig-4-1-3.png)](docs/images/fig-4-1-3.png)

*Figure 5. Pulse multiplier (top) and its Proteus simulation (bottom; the green trace is the output).*

The circuit implements `OUTPUT = (A·B) + (A·C) + (B·C)` with AND and OR gates, so the output is high whenever at least two of the three Hall signals are high. This triples the pulse rate of a single Hall channel. At low speed this gives more pulses inside each 50 ms window, which reduces the quantization error of the measurement.

### 2.5 Build

[![Circuit schematic](docs/images/fig-5-1.png)](docs/images/fig-5-1.png)

*Figure 6. Schematic of the built circuit.*

The circuit is soldered on perforated copper board so that signals are easy to probe and parts are easy to change. Motor Hall and phase wires go through terminal blocks before the driver, so voltages can be measured without touching solder joints.

---

## III. Software design

### 3.1 Software requirements

| Group | Requirement |
| --- | --- |
| Control | Set the target speed and tune Kp, Ki, Kd from the interface |
| Monitoring | Throttle voltage, actual speed and the PID terms (error, integral, derivative, output) |
| Testing | Evaluate static and dynamic response (step, sine, triangle, sawtooth, square) |
| Timing | Sampling, PID and ESP32–LabVIEW exchange at a stable 50 ms |
| Accuracy | Speed and voltage error under 5 %, lowest measurable speed 14 rpm |
| Dynamics | Overshoot at most 10 % on a sudden speed increase, hold speed under load changes |

### 3.2 Speed measurement

[![Timing diagram](docs/images/fig-4-2-1.png)](docs/images/fig-4-2-1.png)

*Figure 7. Timing diagram of the pulse-period method.*

Inside each sampling window `Tw = 50 ms`, a timer-based method records the first and last edge and counts the edges:

```
Period_ticks = (last_time_tick − first_time_tick) + (x − 1) × TOP      TOP = 50000, x = timer overflows
T0           = Period_ticks / (f_clock / Prescaler)                    f_clock = 80 MHz, Prescaler = 80
rpm          = (N − 1) / T0 × 60 / Ne                                  Ne = 90
```

`N` is the number of edges in the window, `T0` the time from first to last edge, and `Ne = 30 poles × 3 = 90`. At least **N = 2** edges are needed, which sets the 13.8 rpm floor. If the speed falls so low that a window contains fewer than two edges, the reading is held, and the motor is declared stopped (0 rpm) only when no new edge appears in the following windows.

| Task sequence | Measurement flow | Edge interrupt |
| --- | --- | --- |
| [![Task sequence](docs/images/fig-4-2-2.png)](docs/images/fig-4-2-2.png) | [![Measurement flowchart](docs/images/fig-4-2-3.png)](docs/images/fig-4-2-3.png) | [![Interrupt flowchart](docs/images/fig-4-2-4.png)](docs/images/fig-4-2-4.png) |

### 3.3 Speed control

[![PID controller](docs/images/fig-4-2-5.png)](docs/images/fig-4-2-5.png)

```
u(t) = Kp·e(t) + Ki·∫e(τ)dτ + Kd·de(t)/dt          e(t) = SetSpeed − MeasuredSpeed
```

[![Control algorithm flowchart](docs/images/fig-4-2-9.png)](docs/images/fig-4-2-9.png)

*Figure 8. Control algorithm flowchart.*

Each 50 ms cycle:

1. Receive Kp, Ki, Kd and `SetSpeed` from LabVIEW, and compute the measured speed from the pulses.
2. **Normalize** set and measured speed by `MAX_SPEED_RPM` to a 0–1 scale, so one gain set behaves consistently across the speed range.
3. **Select the mode:** `SetSpeed > 0` runs PID 1 (slider, pin 27). `SetSpeed = 0` switches to PID 2, which follows the waveform sent by LabVIEW (pin 23).
4. Compute the P, I and D terms, with **anti-windup**: the integral term is locked if it leaves `[0, 1]`.
5. **Clamp** the PID output to `[0, 1]` and map it to the PWM range the driver accepts.
6. Send the telemetry back to LabVIEW.

Effect of each gain, measured on the motor:

| Kp | Ki | Kd |
| --- | --- | --- |
| [![Kp sweep](docs/images/fig-4-2-6.png)](docs/images/fig-4-2-6.png) | [![Ki sweep](docs/images/fig-4-2-7.png)](docs/images/fig-4-2-7.png) | [![Kd sweep](docs/images/fig-4-2-8.png)](docs/images/fig-4-2-8.png) |

Larger Kp gives a faster response but more overshoot and oscillation. A large Ki reaches the set speed quickly but overshoots strongly. A reasonable Kd smooths the response but amplifies noise if it is not balanced with the other two.

### 3.4 LabVIEW interface

[![LabVIEW wiring diagram](docs/images/fig-4-2-10.png)](docs/images/fig-4-2-10.png)
[![LabVIEW user interface](docs/images/fig-4-2-11.png)](docs/images/fig-4-2-11.png)

*Figure 9. LabVIEW block diagram and front panel.*

| Mode | Purpose |
| --- | --- |
| **Step via slider** | Set a fixed target with `LV_SetSpeed`, tune Kp, Ki, Kd, and read settling time, overshoot and steady-state error from the `LV_SetSpeed` – `Motor_Speed` chart |
| **Changing setpoint** | Sine, triangle, sawtooth or square reference with adjustable period, shown on the `LV_WaveformSpeed` chart, to test tracking |
| **Direct throttle** | Open-loop. LabVIEW sends 0–1023 to the PWM on pin 25, which finds the minimum PWM where the motor starts and the maximum PWM at top speed. Use it to set `PWM_MIN` and `PWM_MAX` when changing motors |

### 3.5 Repository structure

```
PID_Speed_Control/
├── docs/
│   ├── images/                   # Report figures and test plots
│   └── calibration/              # Current sensor calibration data and MATLAB script
├── include/                      # Header files (config, PID, speed, filter)
├── lib/                          # Extra libraries (unused ACS712 reference)
├── LabView/                      # LabVIEW monitoring and control interface (LapView_HTDieuKhienTocDo.vi)
├── src/                          # ESP-IDF firmware sources (app_main, drivers)
├── .vscode/                      # Editor configuration
├── CMakeLists.txt                # Top-level ESP-IDF CMake configuration
└── README.md
```

### 3.6 Current sensor calibration

The current is measured with an **ACS712 (20 A)** whose output goes through a resistor divider into an ESP32 ADC pin. Calibration finds the input–output relation of the whole chain (sensor, divider and ADC) so a raw ADC value can be converted to amperes. The current loop is not part of this project (see [Limitations](#vi-limitations-and-known-issues)); this calibration prepares the sensor for the planned current loop.

**Requirement:** mean absolute percentage error below 5 %.

**Model.** The ADC value maps to the pin voltage by `V = ADC / 4095 × 3.3`, and the current is taken as a linear function of the raw reading:

```
I = a · ADC + b
```

**Test setup**

[![Calibration test circuit](docs/images/calib-circuit.png)](docs/images/calib-circuit.png)

*Figure 10. Test circuit: 24 V source, six power resistors (50 W, 10 Ω each) in parallel, the ACS712 in series, and its output to the ESP32.*

1. Connect the six resistors in parallel and close the circuit through the sensor.
2. Read the current on a clamp meter (reference, DC error 1 %) and the raw ADC value on the ESP32, and record both.
3. Repeat with fewer resistors in parallel, down to one, to get different currents.
4. Swap the two sensor terminals to repeat the measurement with the current in the reverse direction (negative values).

**Calibration data** (13 samples)

[![ADC samples and reference current](docs/images/calib-data-table.png)](docs/images/calib-data-table.png)

*Figure 11. Raw ADC, pin voltage and reference current. The lower block is the reverse direction.*

The same data is in [`docs/calibration/calib_data.csv`](docs/calibration/calib_data.csv).

**Regression**

One common line is fitted to both directions in MATLAB ([`calib_current.m`](docs/calibration/calib_current.m)).

[![MATLAB regression plot](docs/images/calib-regression-plot.png)](docs/images/calib-regression-plot.png)

*Figure 12. Forward samples (blue), reverse samples (red) and the common regression line.*

```
I = 0.011962 · ADC − 23.565
```

The line crosses 0 A at about ADC = 1970 (1.59 V).

**Reliability.** The coefficient of determination compares the residual error with the spread of the reference currents:

$$
R^2 = 1 - \frac{SS_{res}}{SS_{tot}} = 1 - \frac{\sum_{i=1}^{n}\left(I_i - \hat{I}_i\right)^2}{\sum_{i=1}^{n}\left(I_i - \bar{I}\right)^2}
$$

`I_i` is the reference current of sample *i*, `Î_i = a·ADC_i + b` the value from the line, `Ī` the mean reference current and `n` the number of samples.

| Metric | Value |
| --- | --- |
| Samples `n` | 13 |
| Slope `a` | 0.011962 A per count |
| Offset `b` | −23.565 A |
| **R²** | **0.99997** |
| RMSE | 0.040 A |
| Mean absolute error | 0.031 A |
| Maximum absolute error | 0.078 A |
| Mean absolute percentage error (11 non-zero samples) | 0.51 % |

R² close to 1 shows the response is linear over the tested range (about −13 A to +11 A), and the errors in amperes give the accuracy. These errors are measured on the same 13 samples used for the fit, so the check below uses separate readings.

**Verification with new readings**

[![Verification against the clamp meter](docs/images/calib-validation-table.png)](docs/images/calib-validation-table.png)

*Figure 13. Current from the ADC against the clamp meter, with the percentage error per row.*

| Metric (14 readings, 12 non-zero) | Value |
| --- | --- |
| Mean absolute percentage error | 3.48 % (below the 5 % requirement) |
| Largest percentage error | 7.92 % at 2.4 A |
| Mean absolute error | 0.22 A |
| Maximum absolute error | 0.32 A |
| R² against the clamp meter | 0.9992 |

The mean error meets the requirement, but individual readings can reach or exceed 5 % at low current (one row at 5 %, one at 7.92 %), where a fixed error of about 0.2 A is a larger share of the reading. The clamp meter itself has 1 % error on the DC range.

---

## IV. Getting started

- **Framework & Toolchain:** **ESP-IDF** (CMake / `idf.py`, compatible with ESP-IDF v4.x and v5.x; uses `gptimer` + `adc_oneshot` on v5.x, `timer` + `adc1` on v4.x, and FreeRTOS task notifications for the 50 ms loop).
- **Board:** ESP32 (`esp32doit-devkit-v1` / ESP32-WROOM-32).
- **UART configuration:** `UART_NUM_0` at **115200 baud**, 8N1. Runtime logs are disabled (`esp_log_level_set("*", ESP_LOG_NONE)`) so `UART0` stays clean for binary frames.
- **Packet format (little-endian):**
  - **PC → ESP32 (`42 bytes`):** `potRaw` (`int16_t`, bytes `0..1`), `waveformSetSpeed` (`double`, `2..9`), `Kp` (`double`, `10..17`), `Ki` (`double`, `18..25`), `Kd` (`double`, `26..33`), `setSpeed` (`double`, `34..41`).
  - **ESP32 → PC (`45 bytes`):** `1 byte` start marker `'S'` (`0x53`) + `44 bytes` `SensorData` struct (`inputVoltage`, `outputVoltage`, `potValue`, `outputAdcRaw`, `rpm`, `set_speed_feedback`, `pid_error`, `pid_integral`, `pid_derivative_rate`, `pid_output_raw`, `pid_output_pwm_final`).

**Build and flash (ESP-IDF)**

```bash
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash
```

> **Tip:** If LabVIEW reads immediately on power-up, disable bootloader logs in `idf.py menuconfig` (`Bootloader config -> Bootloader log verbosity -> No output`) and set console output to `None` (`Component config -> ESP System Settings -> Channel for console output -> None`).

**Run the interface**

1. Flash the firmware to the ESP32.
2. Open `LabView/LapView_HTDieuKhienTocDo.vi` in LabVIEW and select the ESP32 serial port.
3. Start with direct-throttle mode to find `PWM_MIN` and `PWM_MAX` for your motor, then switch to slider mode and tune the gains.

---

## V. Verification

### 5.1 Test conditions

Measured on the bench with the motor's own Hall sensors. Reference instruments: a tachometer for speed, an oscilloscope for pulse timing, and a multimeter (VOM) for voltage. Load tests were done by hand-braking the motor in light and heavy steps.

### 5.2 Summary of results

| # | Test | Result |
| --- | --- | --- |
| 1 | Speed algorithm against tachometer, oscilloscope and serial monitor | 49.7 rpm: 49.5 calculated, 49.58–50.02 on serial. 148.9 rpm: 148.8, 148.69–149.44. 375.4 rpm: 375, 375.68–376.51 |
| 2 | Lowest measurable speed | 13.8 rpm on serial, 13.77 calculated, 13.9 tachometer |
| 3 | Speed error against tachometer at 61.3, 166.3 and 257 rpm | Below 5 % at all three |
| 4 | Measurement spread | Standard deviation 0.26, 0.27 and 0.25 rpm at those three speeds |
| 5 | Step response | See table below, overshoot within 10 % |
| 6 | Tracking of sine and triangle references (T = 5, 10, 15 s) | Best in 100–150 rpm, error below 5 % when the setpoint changes by less than 4 rpm per 50 ms |
| 7 | Load change at 50, 100 and 150 rpm | Speed dips on load, recovers to the set speed with small oscillation, short overshoot on release |
| 8 | ADC voltage against VOM (theoretical gain `V = 3.3 / 4095 × ADC`) | Mean error 0.75 %, maximum 2.93 % at 1.33 V |
| 9 | 50 ms ESP32–LabVIEW cycle | Receive and reply complete inside one 50 ms cycle on the oscilloscope |

**Step response (Kp = 0.7, Ki = 0.2, Kd = 0.14)**

[![Step response](docs/images/fig-6-2-1.png)](docs/images/fig-6-2-1.png)

| Change | Overshoot | Settling time |
| --- | --- | --- |
| 150 → 180 rpm | 4.4 rpm (2.5 %) | 0.4 s |
| 70 → 150 rpm | 8.3 rpm (4.6 %) | 1.2 s |
| 200 → 130 rpm | 13.8 rpm (7.67 %) | 1.6 s |
| 150 → 20 rpm | 17 rpm (9.4 %) | 2.05 s |

Overshoot is larger and settling is slower when decelerating, since there is no active braking and the motor slows only by coasting.

**Pulse measurement on the oscilloscope**

| 49.7 rpm | 148.9 rpm | 375.4 rpm | 13.9 rpm |
| --- | --- | --- | --- |
| [![49.7 rpm](docs/images/fig-6-1-1.png)](docs/images/fig-6-1-1.png) | [![148.9 rpm](docs/images/fig-6-1-2.png)](docs/images/fig-6-1-2.png) | [![375.4 rpm](docs/images/fig-6-1-3.png)](docs/images/fig-6-1-3.png) | [![13.9 rpm](docs/images/fig-6-1-4.png)](docs/images/fig-6-1-4.png) |

**Tracking and load tests**

| Sine reference | Triangle reference |
| --- | --- |
| [![Sine tracking, plot 1](docs/images/fig-6-2-2-1.png)](docs/images/fig-6-2-2-1.png) | [![Triangle tracking, plot 1](docs/images/fig-6-2-3-1.png)](docs/images/fig-6-2-3-1.png) |
| [![Sine tracking, plot 2](docs/images/fig-6-2-2-2.png)](docs/images/fig-6-2-2-2.png) | [![Triangle tracking, plot 2](docs/images/fig-6-2-3-2.png)](docs/images/fig-6-2-3-2.png) |

| 50 rpm, no load and loaded | 100 rpm | 150 rpm |
| --- | --- | --- |
| [![Load test at 50 rpm](docs/images/fig-6-2-4.png)](docs/images/fig-6-2-4.png) | [![Load test at 100 rpm](docs/images/fig-6-2-5.png)](docs/images/fig-6-2-5.png) | [![Load test at 150 rpm](docs/images/fig-6-2-6.png)](docs/images/fig-6-2-6.png) |

**Timing and voltage checks**

[![ADC error against VOM](docs/images/fig-6-3-1.png)](docs/images/fig-6-3-1.png)
[![ESP32 and LabVIEW 50 ms cycle](docs/images/fig-6-3-2.png)](docs/images/fig-6-3-2.png)

---

## VI. Limitations and known issues

- Speed loop only. There is no current loop, so response is slower and slightly oscillatory during acceleration, braking and load changes.
- No active braking, so deceleration takes longer than acceleration.
- Below about 13.8 rpm the speed cannot be measured, because a 50 ms window then holds fewer than two edges.
- Tracking error is clearly larger in the 20–40 rpm range, and grows when the reference changes quickly (for example T = 5 s).
- Gains were tuned for around 150 rpm, the working range of the vehicle. Other ranges may need retuning.
- Tested on one wheel on a bench, not on the full six-wheel vehicle or under road load (multi-wheel coordination on the full rover is not implemented yet).

---

## VII. Future improvements

- Synchronize FreeRTOS tasks across the central ESP32 and all six wheel controllers on the rover.
- Add a current loop inside the speed loop for smoother acceleration, more accurate braking and better rejection of sudden load changes.
- Add active braking to shorten deceleration.

---

## Credits

Specialized project (Đồ án chuyên ngành), semester 251, Faculty of Transportation Engineering, Ho Chi Minh City University of Technology (HCMUT, VNU-HCM).
Authors: Võ Thị Hoàng Châu, Nguyễn Tiến Thọ. Supervisor: Dr. Trần Đăng Long.
