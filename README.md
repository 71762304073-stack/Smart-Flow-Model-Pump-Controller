# Mini-Flow-Model-Pump-Controller
ESP32-based Mini Flow Model Pump Controller using Embedded C, PWM, ADC pressure monitoring, UART commands, and overpressure protection.

# Mini Flow Model Pump Controller

## Project Overview

The Mini Flow Model Pump Controller is an ESP32-based embedded system developed using Embedded C and ESP-IDF.

This project demonstrates pump control using BPM-based PWM, pressure sensor monitoring, UART command communication, system state management, and overpressure protection.

The system is simulated using Wokwi.

## Features

- ESP32-based pump control
- PWM-based pump operation
- Adjustable BPM control
- Pressure monitoring using ADC
- Pressure filtering
- Overpressure detection and automatic shutdown
- IDLE, RUNNING, and FAULT state machine
- UART-based command control
- CSV telemetry logging at 10 Hz
- Fault recovery mechanism

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit C V4 | Main controller |
| LED | Simulated pump output |
| 220Ω resistor | LED current limiting |
| Potentiometer | Simulated pressure sensor |

## Pin Configuration

| ESP32 GPIO | Connection |
|---|---|
| GPIO 18 | PWM LED output |
| GPIO 34 | Pressure sensor ADC |
| GPIO 16 | UART1 RX |
| GPIO 17 | UART1 TX |

## Software and Tools

- Embedded C
- ESP-IDF v6.1.1
- Visual Studio Code
- Wokwi Simulator
- GitHub

## System Operation

1. ESP32 initializes PWM, ADC, and UART communication.
2. The potentiometer provides a simulated pressure input.
3. ADC readings are converted into pressure values.
4. The controller operates the pump using the configured BPM.
5. UART commands allow the user to control the system.
6. If pressure exceeds the configured limit, the controller enters FAULT state and stops the pump.
7. The fault can be cleared after pressure returns below the limit.
8. Telemetry is transmitted in CSV format.

## UART Commands

| Command | Function |
|---|---|
| START | Starts pump control |
| STOP | Stops pump control |
| STATUS | Displays system status |
| SET BPM 100 | Changes BPM to 100 |
| SET PMAX 240 | Changes pressure limit to 240 mmHg |
| CLEAR FAULT | Clears an active fault when pressure is safe |

**UART Configuration:** 115200 baud rate.

## CSV Data Logging

The controller records the following parameters:

- Timestamp
- ADC reading
- Pressure (mmHg)
- BPM
- System state

### Example CSV Output

```csv
timestamp,adc,pressure,bpm,state
100,820,60.1,120,IDLE
200,820,60.1,120,RUNNING
300,1200,87.9,120,RUNNING
```
The values above are illustrative.

## Project Screenshots

## 1. PWM Output
[PWM Output]-(pwm_output.png)

## 2. Pressure Monitoring
[Pressure Monitoring]-(pressure_monitoring.png)

## 3. UART Commands
[UART Commands]-(uart_commands.png)

## 4. CSV Telemetry
[CSV Telemetry]-(CSV.telemetry.png)

## Safety Mechanism

The controller continuously monitors pressure. When the measured pressure exceeds the configured pressure limit, the system enters FAULT state and switches off the PWM output.

The controller requires pressure to return below the limit before allowing fault recovery.

## Project Limitations

- Pressure is simulated using a potentiometer.
- Pressure conversion is a linear approximation and is not calibrated.
- The LED represents the pump output; no physical medical pump is controlled.
- This is an educational simulation, not a medical device.

## Project Outcome

The project demonstrates embedded firmware development, sensor interfacing, PWM control, UART communication, state-machine implementation, fault handling, and CSV-based telemetry monitoring.
