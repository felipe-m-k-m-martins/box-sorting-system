# Automated Box Sorting System

Group project that classifies boxes as small (P), medium (M) or large (G) on a conveyor belt and moves them with two robotic arms. An ESP32 runs all the decision logic and a web control panel, and an Arduino Mega with a RAMPS 1.4 shield drives the stepper motors.

![The sorting system: two arms and the conveyor with the infrared sensor column](images/photo-system.jpg)

## Overview

Final project of the Microcontroller Systems course at UTFPR (2026). A first arm places a box on the conveyor, three infrared barriers measure its height while it passes, a limit switch stops the belt at the end, and a second arm picks the box up. The system is controlled and monitored from a web page, a local OLED display, an RGB LED and a buzzer. It has an emergency mode triggered by a button, the web page or a dedicated alarm sensor, and a separate high temperature alarm.

## System architecture

The two boards have separate roles:

- **ESP32 (PAT-DAELN v2.1 board): decides everything.** State machine, classification, conveyor on and off, emergency handling, web server, OLED, RGB LED and event log.
- **Arduino Mega 2560 + RAMPS 1.4: executes.** Runs the motor sequences it receives and reports the raw state of the sensors. It makes no classification decisions.

The ESP32 firmware uses both cores with FreeRTOS:

| Core | Task | Work |
|---|---|---|
| 0 | `TaskControle` | State machine, classification, arm and conveyor commands, I2C polling of the Mega, conveyor test |
| 1 | `TaskComunicacao` | Wi-Fi, web server, OLED, RGB LED, event log |

Only core 0 talks to the I2C bus. Core 1 reads a copy of the system state protected by a mutex, and log messages go from core 0 to core 1 through a FreeRTOS queue.

### Communication with the Mega (I2C, address 0x08)

- **ESP32 to Mega, commands:** `pp` / `sp` (arm 1 pick / place), `pp2` / `sp2` (arm 2 pick / place), `ce` / `cd` (conveyor on / off), `em` / `em0` (emergency on / off, aborts any movement in progress).
- **Mega to ESP32, sensors:** one byte with the three infrared barriers, the limit switch, the alarm sensor and a heartbeat bit that toggles on every loop of the Mega, so the ESP32 can tell when the Mega stops responding.

### Classification

While the belt runs, each infrared barrier (KY-032) that sees the box for 3 consecutive readings stays marked until the end of the run. When the limit switch fires, the belt stops and the box is classified by how many barriers were triggered: 1 is small, 2 is medium and 3 is large.

### State machine

```mermaid
stateDiagram-v2
    [*] --> OFF
    OFF --> IDLE: system on
    IDLE --> B1: start cycle
    B1 --> ESTEIRA: arm 1 placed the box
    ESTEIRA --> FIM_CURSO: limit switch
    FIM_CURSO --> B2_PEGAR: box classified
    B2_PEGAR --> B2_SOLTAR
    B2_SOLTAR --> CICLO_DONE
    CICLO_DONE --> B1: loop mode
    CICLO_DONE --> IDLE: single cycle
    IDLE --> EMERGENCIA
    B1 --> EMERGENCIA
    ESTEIRA --> EMERGENCIA
    B2_PEGAR --> EMERGENCIA
    EMERGENCIA --> IDLE: reset
```

Emergency can interrupt any state. It has three sources: the S4 button on the board (hardware interrupt), the web page and the alarm sensor read by the Mega (polled over I2C). In emergency the buzzer plays a siren, the LED turns red and the Mega aborts its movements. Reset (S6 button or web page) returns to idle, or to off if the system was switched off, and leaves the arms where they stopped.

The temperature alarm is separate from the emergency. When the LM35 reads 45 °C or more, the ESP32 stops the conveyor, keeps the buzzer on, turns the LED red and pauses the state machine. It does not abort the arm movements on the Mega. The alarm clears by itself when the temperature falls to 40 °C or less, without a reset.

A separate conveyor test mode runs the belt, classifies one box using only the sensors and updates the same counters, without moving the arms.

## Hardware

| Part | Use |
|---|---|
| ESP32 on PAT-DAELN v2.1 | Main controller, OLED (SSD1306), RGB LED, buzzer, S4 and S6 buttons |
| LM35 on GPIO36 | Temperature alarm |
| Arduino Mega 2560 + RAMPS 1.4 | Motor drivers and sensor inputs |
| 3 NEMA 17 (A4988) | Lift of arm 1, lift of arm 2, conveyor |
| 2 28BYJ-48 (ULN2003) | Fork of each arm |
| 2 AK85H (MA860H driver) | Base rotation of each arm |
| 3 KY-032 infrared sensors and a limit switch | Box height and end of belt |
| Boolean alarm sensor on the Mega | Simulated fire detection |

| Arms and sensor column | The two arms |
|---|---|
| ![Arms with the fork and the KY-032 sensor column](images/photo-arms-sensors.jpg) | ![Both arms with the rotating base and the lead screw lift](images/photo-arms.jpg) |

![Electrical cabinet with the Arduino Mega and RAMPS 1.4, power supplies and motor drivers](images/photo-cabinet.jpg)

## Web control panel

The ESP32 serves a single page that polls `/status` every second over HTTP. It turns the system on and off, starts single or continuous cycles, stops and resets the process, triggers and resets the emergency, runs the conveyor test and shows the counters, the RGB LED state, Wi-Fi status, the alarms and an animated side view of the plant. The page is stored in the firmware itself.

![Web control panel served by the ESP32, rendered from the firmware's HTML with the system idle](images/web-panel.png)

## Current limitations

- **Destination per category:** both arms make the same movement for every box, so boxes are classified and counted but not yet placed in a different compartment per category.
- **Movement timing:** the Mega does not report when a movement ends, so the automatic cycle waits a fixed 11 s for each arm movement.
- **Classification accuracy:** not formally measured with a series of repeated tests.
- **Mega firmware:** the final version of the Arduino Mega firmware is not in this repository. The command protocol it implements is described above.

## Python model of the classification logic

`tools/sorting_model.py` reproduces in Python the decision logic of the ESP32 firmware: decoding of the sensor byte from the Mega, the 3 reading debounce of the limit switch, the 3 reading latch of each infrared barrier, the P / M / G / ERRO classification and the LM35 alarm hysteresis (on at 45 °C, off at 40 °C). Each step of the model is one loop of `TaskControle`. It is useful to check how a given sequence of sensor readings would be classified, for example a sequence copied from the `[SENSORES]` serial output.

```
python tools/sorting_model.py 0x00,0x01,0x01,0x01,0x03,0x03,0x03,0x08,0x08,0x08
category: M
```

`tools/test_sorting_model.py` has pytest tests for the model (`python -m pytest tools`), and a GitHub Actions workflow runs them on every push.

The model and its tests were added in December 2026, after the original project. They are a PC simulation only: they were not run against the hardware and they do not change the firmware.

## Serial log reader

While it runs, the ESP32 prints one `[SENSORES]` line every 300 ms on the serial port with the raw state of S1, S2, S3, the limit switch and the alarm sensor, and a warning when the Mega stops answering. `tools/serial_log.py` reads a saved serial monitor capture (the Arduino IDE timestamps are optional), converts each line into the sensor byte used by the model, lists when each sensor changed and splits the capture into conveyor runs at each rising edge of the limit switch, with the barriers seen and the resulting category for each run.

```
python tools/serial_log.py capture.txt           summary, sensor changes and runs
python tools/serial_log.py capture.txt --bytes   sensor bytes for sorting_model.py
```

The serial lines are sampled every 300 ms while the control task reads the Mega about every 50 ms, so the category per run is an estimate of what the firmware latched, not an exact replay. The reader has pytest tests in `tools/test_serial_log.py` that run in the same workflow.

The serial log reader was added in December 2026, after the original project. It was tested only with captures built from the firmware's print format, not with a log recorded on the hardware, and it does not change the firmware.

## ESP32 pin map and firmware constants

`tools/firmware_constants.py` reads the numeric constants of the ESP32 firmware and prints the pin map and the layout of the sensor byte sent by the Mega. The tables below are its output.

| GPIO | Use |
|---|---|
| GPIO5 | RGB LED, blue (digital) |
| GPIO18 | RGB LED, green (LEDC PWM, mixes the yellow) |
| GPIO19 | RGB LED, red (digital) |
| GPIO21 | I2C SDA, Mega at 0x08 and OLED at 0x3C |
| GPIO22 | I2C SCL |
| GPIO23 | Buzzer |
| GPIO25 | S6 button, reset |
| GPIO26 | RGB LED power enable, set HIGH at start |
| GPIO32 | S4 button, emergency (interrupt on falling edge) |
| GPIO36 | LM35 analog input |

| Bit | Mask | Sensor byte from the Mega |
|---|---|---|
| 0 | 0x01 | S1 infrared barrier, labeled small (Pequena) in the firmware |
| 1 | 0x02 | S2 infrared barrier, labeled medium (Media) |
| 2 | 0x04 | S3 infrared barrier, labeled large (Grande) |
| 3 | 0x08 | Limit switch at the end of the belt |
| 4 | 0x10 | Heartbeat, toggles on every loop of the Mega |
| 5 | 0x20 | Alarm sensor |

```
python tools/firmware_constants.py         pin map and sensor byte
python tools/firmware_constants.py --all   every numeric constant
```

`tools/test_firmware_constants.py` runs in the same workflow and checks that the Python model and the serial log reader use the same bit masks, debounce counts, temperature limits and print period as the firmware, and that the GPIO table above lists the same pins as the firmware. If the firmware constants change, these tests fail until the model is updated.

The pin map script and its tests were added in December 2026, after the original project. They only read the firmware source on a PC: the pin map was taken from the code, not checked again on the hardware, and the firmware is unchanged.

## Repository structure

```
firmware/esp32/box_sorting_esp32/box_sorting_esp32.ino   ESP32 firmware, including the web page
images/                                                   photos and the web panel
tools/                                                    Python model of the classification logic, serial log reader, firmware constant reader and tests
```

Comments in the firmware are in Portuguese.

## How to build

- Arduino IDE with the ESP32 core 3.x (the firmware uses the 3.x timer and LEDC API)
- Libraries: Adafruit GFX and Adafruit SSD1306
- Set `ssid` and `password` at the top of the file before uploading

## Credits

Final project of the Microcontroller Systems course at UTFPR by Gabriela Bosco Azevedo, Felipe Martins and Lucas Hemann Horn.

## Attribution and usage

This repository is shared for portfolio and educational purposes. It is a group project by Gabriela Bosco Azevedo, Felipe Martins and Lucas Hemann Horn. No license is granted for reuse or redistribution of the code, images or text. If you want to use any of it, please contact me on [LinkedIn](https://www.linkedin.com/in/felipe-m-k-m-martins).

## Author

Felipe Martins, Mechatronics Engineering student at UTFPR, double degree at ENSTA.
[LinkedIn](https://www.linkedin.com/in/felipe-m-k-m-martins)
