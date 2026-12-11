# AMR Web Control & Monitoring HMI

A browser-based control and monitoring interface for a SEER-controller autonomous mobile robot (AMR), written in Python with Flask. It drives the robot over **Modbus TCP** and reads extra status through the **SEER TCP Status API**, so any phone, tablet or PC on the robot's network can jog the robot and watch its state without installing software.

## Features

- **Manual jog control:** forward, back, left, right (omnidirectional) and rotate CW/CCW from a touch-friendly web page.
- **Dead-man (hold-to-move) safety:** the robot moves only while a button is held. Releasing it, switching apps, or the page losing focus sends a stop.
- **STOP button** that pulses the controller's stop register.
- **Live telemetry:** position (X, Y, yaw), battery level, velocities, mileage, runtime and steering motor angles.
- **Fault and block diagnostics:** fatal, error and warning codes are decoded into categories (drive, localization, navigation, safety/sensor, controller). Block reasons (laser, ultrasonic, collision, 3D camera and others) are shown with a timestamped log.
- **Login with session timeout** to keep the controls from being used by anyone on the network.

## How it works

| Thread | Rate | Job |
|---|---|---|
| Motion loop | ~7 Hz (every 0.15 s) | Writes Vx, Vy and ω velocity commands to holding registers as IEEE-754 floats |
| Status loop | 1 Hz | Reads position, battery, speeds, fault codes and block state from input registers and discrete inputs |
| TCP status loop | 2 Hz | Requests JSON status from the SEER TCP API (port 19204) to read steering motor angles |

- 32-bit floats are packed into and out of two 16-bit Modbus registers with `struct`.
- Shared Modbus access is protected with thread locks.
- On a communication error the client closes, waits and reopens the connection automatically.

## Setup

```bash
pip install -r requirements.txt

# Set your robot IP and login (do not hard-code real credentials)
export AMR_ROBOT_IP=192.168.1.50
export AMR_HMI_USER=admin
export AMR_HMI_PASS=your-password
export AMR_HMI_SECRET=some-random-string

python amr_hmi.py
```

Open `http://<pc-ip>:8000` from any device on the same network.

> Register addresses in `amr_hmi.py` follow the robot's Modbus map. Check them against your controller's documentation before use.

## Safety

This is a manual jog tool for testing and commissioning. Use it at low speed, with a clear area and the robot's own safety systems (laser scanner fields and emergency stop) active.

## Tech

Python · Flask · pyModbusTCP · Modbus TCP · SEER TCP API · HTML/JavaScript
