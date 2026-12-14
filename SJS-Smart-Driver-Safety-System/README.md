# SJS Labs – Smart Driver Safety System

Prototype vehicle-control and driver-monitoring system combining an ESP32 motor controller, ESP32-CAM and a Python computer-vision application.

> Developed under **SJS Labs | Projects & Innovation**. This repository documents a prototype project.

## Features
- ESP32 car controller drives a TB6612FNG motor driver.
- ESP32-CAM provides a camera stream and status endpoint.
- Python application uses MediaPipe / OpenCV for face and eye monitoring.
- MQ-3 alcohol sensor input is used by the car controller.
- Phone/laptop interface communicates with the Python service and ESP32 devices.

## Hardware / Components
- ESP32-WROOM car controller
- AI Thinker ESP32-CAM
- TB6612FNG motor driver
- MQ-3 sensor
- Buzzer and warning LED
- DC motors and suitable motor power supply

## Software / Technologies
- Arduino C++
- Python
- OpenCV
- MediaPipe
- Flask / Flask-SocketIO
- NumPy, SciPy and Requests

## Repository contents
See the source folders for firmware and server code. `docs/` contains supplied diagrams or documentation where available.

## Setup
1. Install Arduino IDE and ESP32 board support.
2. In each ESP32 sketch folder, copy `secrets.example.h` to `secrets.h`. Set Wi-Fi details and the same strong random `TOKEN` in both copies. Set a private unlock password in the car sketch configuration.
3. Install each sketch's required ESP32 libraries and upload to the matching board.
4. In this folder, create a Python virtual environment and install dependencies with `python -m pip install -r Driver_Safety_Car_v2/requirements.txt`.
5. In PowerShell, set `$env:SAFETY_TOKEN` to the same token configured in both sketches, set a private `$env:CAR_GPS_PIN`, then run `python Driver_Safety_Car_v2/Driver_Safety_Car_AUTO_IP.py`.
6. Follow `README_LAPTOP_SETUP.txt` for the original setup notes and optional tunnel workflow. Review all settings before using any remote access feature.

## Safety, security and limitations
This prototype can actuate motors and remote controls. Test with wheels raised and motor power disconnected until logic is verified. Never use it to control a real road vehicle. Keep the tunnel private; do not expose the control page publicly. Keep tokens, Wi-Fi passwords and phone PINs out of Git. Alcohol sensing and drowsiness detection are not certified safety systems.

- Remove or keep private all real credentials, tokens, private network addresses and personal data.
- Verify wiring, voltage levels and actuator behavior before powering the complete prototype.
- This project is an educational / demonstration prototype, not a certified safety system.

## Author
**SJS Labs – Projects & Innovation**
