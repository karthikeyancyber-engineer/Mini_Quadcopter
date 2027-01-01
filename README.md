# ESP32-CAM Quadcopter 🚁

An ESP32-CAM-based Wi-Fi-controlled quadcopter featuring motion sensing, motor control, and flight-control logic. This project brings together embedded programming, wireless communication, sensor integration, and quadcopter control in a compact DIY build.

## Features

- ESP32-CAM-based controller and Wi-Fi interface
- MPU6050 accelerometer and gyroscope for motion sensing
- Attitude estimation using accelerometer and gyroscope data
- PID-based stabilization control
- X-frame quadcopter motor mixing
- Four brushed DC motor outputs
- MOSFET-based motor drivers
- Wi-Fi control from a phone or compatible device
- Emergency-stop and signal-loss protection

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32-CAM (AI Thinker) | Main controller and Wi-Fi communication |
| MPU6050 | Measures acceleration and angular velocity |
| 4 × brushed DC motors | Quadcopter propulsion |
| AO3400A MOSFETs | Motor switching / driver stage |
| Battery and power regulation | Supplies the controller and motors |
| Quadcopter frame and propellers | Mechanical structure and propulsion |

## How It Works

1. The MPU6050 measures the quadcopter's acceleration and angular velocity.
2. The ESP32-CAM processes the sensor data to estimate the quadcopter's orientation.
3. Accelerometer and gyroscope readings are combined for attitude estimation.
4. The PID controller calculates corrections to help stabilize the quadcopter.
5. The X-frame motor mixer distributes throttle and stabilization commands across the four motors.
6. Wi-Fi commands provide wireless control through a compatible device.
7. Emergency-stop and signal-loss protection help manage motor output when required.

## Software and Development

- Arduino IDE
- ESP32 board support package
- C++ / Arduino framework
- MPU6050 and I²C libraries
- Wi-Fi communication

## Repository Structure

```text
Mini_Quadcopter/
├── README.md
├── [Arduino firmware file]
├── Images/
└── Circuit_Diagram/
```

## Safety

- Remove propellers during initial electronics and motor-output checks.
- Verify motor order and rotation direction before operation.
- Use an appropriate battery, regulator, wiring, and motor-driver circuit.
- Confirm that the controller and sensors receive the correct voltage.
- Keep people, animals, and property clear of the propeller area.
- Follow local rules for unmanned aircraft and radio operation.

## Project Goal

The goal of this project is to build and understand a Wi-Fi-controlled quadcopter using the ESP32-CAM, combining embedded systems, motion sensing, wireless communication, and motor-control concepts in one practical electronics project.

---

**Repository:** https://github.com/karthikeyancyber-engineer/Mini_Quadcopter
