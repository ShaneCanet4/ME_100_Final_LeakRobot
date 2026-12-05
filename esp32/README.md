# ESP32 Microcontroller Firmware

This folder contains the MicroPython code that runs on the project's ESP32
boards. The robot firmware reads the safety sensors, drives the motors, and
communicates with the computer over ESP-NOW through the main-control board.
The main-control board connects to the computer over USB, forwards radio
messages, and runs local motor tests. These files are the embedded firmware;
they are separate from the desktop application.

## Digital-twin desktop application

The Python application that displays the map, plans search routes, and
communicates with the ESP32 is [`main.py`](https://github.com/ShaneCanet4/ME_100_Final_LeakRobot/blob/pid-exp/main.py).
The repository's [README](https://github.com/ShaneCanet4/ME_100_Final_LeakRobot/blob/pid-exp/README.md)
has desktop setup and run instructions.

## Files in this folder

| File | Purpose |
| --- | --- |
| `esp32_robot_control.py` | Robot-board firmware entry point. Receives USB-bridged commands over ESP-NOW, runs scheduled motor paths and PID/IMU motion control, services safety sensors, and reports status to the computer. Save as `main.py` on the robot ESP32. |
| `esp32_main_control.py` | Main-control-board firmware entry point. Connects to the computer over USB serial, forwards commands and replies over ESP-NOW, and supports local control-board motor tests. Save as `main.py` on the main-control ESP32. |
| `board_display.py` | Initializes and updates the ST7789 TFT status display on the main-control board; the robot firmware can also use it when a supported TFT is attached. |
| `motor_driver.py` | PWM and direction output helpers for the robot's L298N-style motor driver. |
| `main_control_motor_driver.py` | PWM and direction output helpers for local motor tests on the main-control board. |
| `motor_test_protocol.py` | Shared message formats, limits, and default drive calibration values for bounded motor tests and scheduled paths. |
| `obstacle_safety.py` | RCWL-1601 ultrasonic ranging and stop/resume safety logic. It filters readings and reports obstacle events over ESP-NOW. |
| `water_safety.py` | Water-sensor wet/dry state machine. The GPIO interrupt only records an event; the main robot loop handles stopping, radio messages, and status indicators. |
| `lsm6dsox.py` | MicroPython I2C driver for the LSM6DSO/LSM6DSOX accelerometer and gyroscope used for motion feedback. |
| `robot_motion.py` | Differential-drive geometry helpers for converting wheel dimensions and requested movement into encoder tick calculations. |
| `__init__.py` | Marks this folder as a Python package for desktop-side imports and development tools. |
| `st7789py.py`, `vga1_16x32.py` | Display driver and font dependencies used by `board_display.py`. These may need to be copied into this folder from their upstream projects and installed on the main-control board. |

## Copying firmware to a board

In Thonny, connect to the intended MicroPython ESP32 and save that board's
entry-point file as `/main.py` on the device. Copy its required helper modules
to the device root as well; the computer-side `esp32/` directory name is not
used on the board. The robot board needs `esp32_robot_control.py`,
`motor_driver.py`, `motor_test_protocol.py`, `obstacle_safety.py`,
`water_safety.py`, and `lsm6dsox.py`. The main-control board needs
`esp32_main_control.py`, `board_display.py`, `main_control_motor_driver.py`,
`motor_test_protocol.py`, `st7789py.py`, and `vga1_16x32.py`.
For a TFT-equipped robot board, also copy `board_display.py`, `st7789py.py`, and
`vga1_16x32.py`; the robot firmware treats its display as optional.

The two entry-point files are for different boards. Install only the matching
entry point as `/main.py` on each board. Follow the desktop project README for
the current wiring, radio setup, and launch sequence.
