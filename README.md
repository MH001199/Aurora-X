# Aurora X

Aurora X is a tracked inspection rover built by a UCSI University student engineering team. A handheld controller drives the tracks, operates a five-servo arm, and displays the rover’s camera, thermal, navigation and environmental data.

![Aurora X tracked rover with its mounted robotic gripper](media/rover-and-arm.jpg)

## What the system does

| System | Function |
| --- | --- |
| **Handheld controller · ESP32-S3 N16R8** | Tilt control for driving, two joysticks for the arm, and a Yahboom CI1302 voice module. Four displays show motion, arm pose, environmental readings, and a camera or thermal view with GPS. |
| **Rover · ESP32-S3 N16R8** | Two tracked drive motors with Hall encoders, a PCA9685 for five servos, an IMU, a BME688, an AMG8833 8 × 8 thermal sensor, GPS and three front LEDs. |
| **Camera · ESP32-CAM** | Separate camera firmware serves JPEG snapshots over the rover’s Wi-Fi network. The camera has its own GPIO map and builds as a third sketch. |

The two joysticks control the arm’s shoulder, elbow, base and wrist. Pressing joystick 1 closes the gripper. Pressing joystick 2 opens it. The green button switches between the RGB and thermal views. The arm HUD shows commanded servo angles.

The v2.6 voice routines target **1.00 m** forward or backward and **90°** left or right. The rover uses both encoders for straight travel and the rover gyro for relative turns. Measured performance depends on track slip, surface and calibration. v2.6 also supports a heat-and-gas alert and an optional operator-armed retreat. The retreat is disabled in the default configuration. The BME688 display reports gas resistance and its trend alongside temperature, humidity and pressure.

## Build and reproduce

1. Read the [component list](docs/BOM.md) and match it to your boards. [Wiring.xlsx](docs/Wiring.xlsx) has controller, rover, I²C and power/camera tabs. The [text wiring guide](docs/Wiring.md) includes the encoder connector pinout and servo channel assignments.
2. Install Arduino-ESP32 **3.3.12** and the libraries listed in the [firmware guide](docs/Firmware-v2.6.md). Select **ESP32S3 Dev Module**, **16 MB flash** and **OPI PSRAM** for both N16R8 boards. Verify the ESP32-CAM variant before enabling its camera pin profile.
3. Open each main `.ino` in its own sketch folder. Keep its companion files together. Set the same Wi-Fi password in the [controller](firmware/AuroraX_Controller_v2_6/ControllerFirmware.cpp), [rover](firmware/AuroraX_Rover_Arm_v2_6/RoverFirmware.cpp) and [camera](firmware/AuroraCamera/CameraFirmware.cpp) before flashing. The public source ships with the example value `AuroraX-CHANGE-ME`.
4. Follow the [bring-up and calibration checklist](docs/Bring-up.md). Start with the actuator rails disconnected. The [rover I²C diagnostic](firmware/AuroraX_Rover_I2C_Diagnostic/) scans both buses without driving motors or servos.

## Project files

| Resource | Contents |
| --- | --- |
| [Firmware](firmware/) | Complete Arduino sketches for the controller, rover and camera, plus the I²C diagnostic. |
| [Controller CAD](cad/controller/) | Two STL files for the printed upper enclosure and base. |
| [Engineering notes](docs/Engineering-Notes.md) | Project evolution, track geometry and the evidence behind the published build. |
| [Competition slides](docs/Aurora-X-Competition.pptx) | The team’s presentation with public project credits. |
| [Photos](media/) | Competition hardware and display bench photos. |

### Hardware verification

The rover diagnostic confirmed the arm controller at `0x40`, its All Call alias at `0x70`, the MPU6500 at `0x68` and the BME688 at `0x77`. The shared sensor-bus scan did not detect the AMG8833 at its configured `0x69` address. Check the thermal breakout on its own before testing integrated thermal operation. The firmware guide records the prior build results and the tests that require the assembled system.

| Handheld controller | Environmental display | 8 × 8 thermal bench test |
| --- | --- | --- |
| ![Enclosed handheld controller](media/controller-enclosure.jpg) | ![Environmental HUD with a gas-resistance trend](media/environment-hud.jpg) | ![Thermal bench display showing an 8 by 8 grid](media/thermal-hud.jpg) |

Built by the **Aurora X team at UCSI University**.
