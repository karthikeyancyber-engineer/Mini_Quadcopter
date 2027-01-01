# ESP32 Drone FC V1 🚁

An experimental Wi-Fi-controlled quadcopter flight-controller project built around an ESP32 platform. The project is intended for learning and experimentation with embedded systems, motor control, sensor fusion, and basic flight stabilization.

> **Project status:** Experimental / under development. Update this README as the hardware and software are tested.

## Features

- ESP32-based flight-control system
- Wi-Fi control from a phone or compatible device
- MPU6050 inertial measurement unit (accelerometer and gyroscope)
- Complementary-filter-based attitude estimation
- PID-based stabilization (if enabled in the current firmware)
- X-frame quadcopter motor mixing
- Four brushed DC motor outputs driven through MOSFETs
- Emergency-stop function
- Signal-loss failsafe

## Hardware

| Component | Purpose |
|---|---|
| ESP32 / ESP32-CAM (AI Thinker) | Main controller and Wi-Fi interface |
| MPU6050 | Measures acceleration and angular velocity |
| 4 × brushed DC motors | Quadcopter propulsion |
| 4 × AO3400A MOSFETs | Motor switching / driver stage |
| Battery and power regulation | Supplies the controller and motors |
| Frame, propellers and wiring | Mechanical and electrical assembly |

**Important:** Confirm the exact controller board used in your current build (standard ESP32 or ESP32-CAM), the motor-driver circuit, battery specifications, and pin assignments before publishing a final hardware diagram. Do not assume that every component listed above is present in the latest build.

## How It Works

1. The MPU6050 provides acceleration and gyroscope readings.
2. The controller processes the sensor readings to estimate the drone's orientation.
3. A complementary filter can combine accelerometer and gyroscope data to reduce attitude-estimation noise and drift.
4. The stabilization controller calculates corrections using PID control, when implemented and enabled.
5. The X-frame mixer distributes the throttle and stabilization corrections across the four motor outputs.
6. Wi-Fi commands provide user control. The failsafe should stop or safely reduce motor output if the control connection is lost.

The exact behavior depends on the firmware version. Review and test the code before flight.

## Repository Structure

A suggested structure for this repository:

```text
ESP32-Drone-FC-V1/
├── README.md
├── src/
│   └── main.ino
├── docs/
│   ├── wiring-diagram.png
│   └── system-overview.png
├── media/
│   ├── drone-photo.jpg
│   └── flight-test.mp4
└── LICENSE
```

Replace the example filenames with the files that actually exist in your project. Add your source code and diagrams before treating the repository as a complete build guide.

## Setup

1. Install the Arduino IDE or the development environment used by your firmware.
2. Install the ESP32 board support package.
3. Install the libraries required by your source code (for example, the MPU6050/I²C libraries used by your implementation).
4. Open the main firmware file.
5. Select the correct ESP32 board and serial port.
6. Check all pin definitions and power connections against your actual wiring.
7. Compile and upload the firmware.

Library names, board selection, and upload settings may vary. Add the exact versions and instructions after confirming the code you are publishing.

## Safety

**Do not test or operate the drone near people, animals, roads, or property.**

- Remove the propellers during initial electronics and motor-output tests.
- Verify motor order, rotation direction, and motor-mixer configuration before fitting propellers.
- Use a suitable battery, regulator, wiring, and motor-driver circuit.
- Check that the controller and sensors receive the correct voltage.
- Test the emergency stop and signal-loss failsafe with propellers removed.
- Secure the frame and keep clear of the propeller area.
- Follow local rules for unmanned aircraft and radio operation.
- Do not attempt flight until the control system has been thoroughly tested and independently checked.

## Testing Checklist

- [ ] ESP32 boots reliably
- [ ] MPU6050 is detected and readings are stable
- [ ] Sensor orientation and axis directions are verified
- [ ] Each motor output is tested individually with propellers removed
- [ ] Motor order and rotation directions are verified
- [ ] Wi-Fi control works reliably
- [ ] Emergency stop works
- [ ] Signal-loss failsafe works
- [ ] PID values are tuned through safe, controlled testing
- [ ] Power system remains within component ratings

## Photos and Demonstration

Add photos of the assembled drone, wiring, controller board, and test setup to the `media/` folder. If available, add a short demonstration video and link it here.

## Contributing

Suggestions, bug reports, and improvements are welcome. If you submit changes, include enough information to reproduce the issue and describe the hardware and firmware versions used.

## License

Choose a license before making the repository public. For example, the MIT License permits broad reuse with attribution. Add the complete license text in a file named `LICENSE` only after deciding which license you want to use.

---

**Note:** This README is an initial project description based on the currently stated design. It is not a verified build manual. Confirm the actual components, wiring, firmware features, and test results before publishing it as final documentation.
