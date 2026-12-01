# Aurora X v2.6

This Arduino release builds on the working v2.3 rover, the v2.4 integration and the v2.4.1 controller wiring. The 28 November hardware reference identifies the fitted components. Its candidate pin plan is for future wiring design. The pin tables here describe the firmware in this release.

## Sketches and build settings

| Sketch folder | Board and build settings |
| --- | --- |
| `AuroraX_Controller_v2_6` | ESP32S3 Dev Module, 16 MB flash, OPI PSRAM |
| `AuroraX_Rover_Arm_v2_6` | ESP32S3 Dev Module, 16 MB flash, OPI PSRAM |
| `AuroraCamera` | Separate classic ESP32-CAM. Select AI Thinker ESP32-CAM and enable the AI-Thinker profile after confirming the board and camera pinout. |

Open the `.ino` with the same name as its folder, with all sibling headers present. The release targets Arduino-ESP32 3.3.12. Both S3 sketches use 115200 baud diagnostics. Choose USB CDC On Boot to match the USB port you use.

The controller, rover and camera each have their own sketch folders. Keep each sketch with its companion files. The S3 firmware targets the ESP32-S3 GPIO map and peripherals.

## Voice commands and thermal plus gas retreat

Voice forward and backward target **1.00 m**. Left and right target a **relative 90° pivot**. The rover uses measured track counts and its IMU, decelerates near the target and checks that the tracks have settled. After “Hi Aurora”, hold both joystick buttons for one second while neutral to authorize the current voice session. Lights on, Lights off and Stop use the existing Yahboom command mapping. Enable `headlightsEnabled` after verifying the LED driver. Distance and angle are targets subject to wheel slip and calibration.

The rover combines a front thermal cluster with a drop in heater-valid BME688 gas resistance. The starting thresholds are three consecutive thermal frames with at least three adjacent hot cells in a 2×2 area, each at or above 50°C and at least 12°C above BME688 ambient temperature. The gas gate requires two independent samples at or below 70% of the parked baseline. Start the sensors parked in clean air. Learning begins after two minutes of valid gas operation and takes twelve cool, parked samples. The alert clears after three cooler recovery samples with gas resistance at or above 85% of the baseline. Tune and validate the thresholds for the fitted modules and surroundings. Raw gas resistance can change with humidity, temperature and VOCs. [Bosch BME688](https://www.bosch-sensortec.com/en/products/environmental-sensors/gas-sensors/bme688) · [Panasonic AMG8833](https://industrial.panasonic.com/sa/products/pt/grid-eye/models/AMG8833)

With both sensors configured the round screen can display `HEAT + GAS ALERT` while automatic movement is disabled. To commission motion, first complete the encoder and IMU calibration and test voice reverse. Then enable `thermalGasRetreatEnabled` and validate `retreatSpeedLimitMps` and stopping distance with the fitted tracks. The selected ceiling is a stop threshold on measured track speed. Default configuration disables the automatic retreat.

1. Verify the rover is stationary and level, the controller is linked and held neutral, and the rear path has room for one metre of reverse plus stopping margin. The installed sensors face forward. The operator checks rear clearance and supervises the move. Firmware requires a continuous 250 ms of neutral, zero motor commands and near-zero encoder speed before authorization.
2. When the HUD shows `REFLEX READY`, hold the green view button for at least two seconds and release, or send `h` in the controller serial monitor. Wait for `RETREAT ARMED`. Each arm is valid for up to 25 seconds and permits one retreat. A short press and release still switches between camera and thermal.
3. When both sensor conditions are confirmed while the rover is armed and stopped, it automatically starts the calibrated reverse routine. Link loss, lease loss, a sensor becoming invalid, excessive tilt or track speed, encoder stall, or a Stop/tilt override ends the move. Press both joystick buttons together or say Stop to cancel. A second long green release or `h` also cancels.
4. After a completed or stopped move, verify the rear path again. To run another automatic retreat, wait for the alert to clear and explicitly arm again.

Install Adafruit GFX, Adafruit BusIO, Adafruit GC9A01A, and Adafruit ST7735 and ST7789 Library for the controller. The installed ST77xx library must contain `Adafruit_ST7796S.h` for the default large display profile. The alternate profile needs Adafruit ILI9341. JPEGDEC is needed for camera viewing. The rover uses Adafruit BME680 Library and Adafruit Unified Sensor for the BME688 raw measurement path. The optional two-radio profile requires RF24 on both S3s.

## What each display shows

| Display | Measurements and status |
| --- | --- |
| Round GC9A01 | Handheld roll and pitch, rover roll and pitch, requested direction, and per-track counts/s. Encoder-derived arrows appear once both forward counting signs are verified. It shows estimated chassis m/s when loaded travel is calibrated, track RPM when output revolutions are calibrated, or raw counts/s. |
| Arm ST7789 | Calculated pose, five servo command angles, motion state and feedback age. Rover feedback reports commanded angles. The HUD explicitly marks locally predicted and stale values. |
| Environment ST7789 | Temperature, humidity, pressure, and filtered gas resistance with a relative baseline and trend face. A raw BME688 reading has no calibrated IAQ or CO₂ equivalent. |
| Large TFT | Button-selectable live RGB or measured 8 × 8 temperature cells with a scale and hotspot. The GPS rail stays visible and shows position, fix age, satellites, HDOP and additional valid GPS measurements when supported. |

## Wiring

See the [controller, rover and camera pin maps](Wiring.md). The [wiring workbook](Wiring.xlsx) groups these connections by module and includes the I²C scan results.

## Track geometry and calibration

The reported track has 55 teeth and measures 450 mm opened out. The drive sprocket has 20 teeth and measures 55 mm across. If 450 mm covers 55 pitch intervals, the estimated pitch is **8.18 mm** and no-slip travel is **163.6 mm per output revolution**. The circumference calculated from the outside diameter is 172.8 mm. For a toothed track, the tooth pitch is the relevant geometric input. If 450 mm was an end-to-end measurement between tooth centers, confirm pitch by measuring over ten intervals and dividing by ten.

1. The seller lists 11 PPR before the gearbox. If that means 11 periods on each channel per motor-shaft revolution, x4 decoding gives 44 counts per motor-shaft revolution and theoretical output CPR is 44 times the actual reduction ratio. The drawing also uses a 22 CPR label without defining its counting convention. Use measured counts. With the tracks raised, mark each output sprocket, rotate it through ten output revolutions and divide each raw x4 count change by ten for `leftCountsPerOutputRev` and `rightCountsPerOutputRev` in `RoverOptions.h`.
2. On the floor, run the loaded rover over a measured straight course. Record `leftCountsPerMetre`, `rightCountsPerMetre`, `autoLeftForwardSign` and `autoRightForwardSign` independently. Repeat over the surfaces where you intend to use the rover. Load, tread compression and slip affect this measurement.
3. With the rover level, verify the mounted IMU axes and clockwise turn sign. Compare several slow clockwise and anticlockwise turns against a marked physical 90°. For optional turn cross-checking, divide the absolute difference between signed left and right track travel by the external turn angle in radians. Enter the measured effective widths separately in `clockwiseEffectiveWidthM` and `counterclockwiseEffectiveWidthM`. A configured check can stop a pivot when the gyro and tracks disagree. Calibrate on the intended surface because the tracks scrub during a pivot.
4. Confirm the motor timeout, steady track counts after stopping, and straight/turn repeatability. Enable `voiceDistancesCalibrated` only with valid measured values in `RoverOptions.h`. A one-metre target and a 90° target still need loaded acceptance tests.

On straight moves, the controller estimates distance from both encoders and corrects heading from the rover gyro. On pivots, the gyro controls the relative angle while the encoders confirm track motion. Absolute compass heading needs a verified MPU-9250 magnetometer and separate calibration on the complete powered chassis. The GPS source is for outdoor location and quality reporting. The NEO-6 data sheet specifies 2.5 m horizontal accuracy under its stated GPS test conditions. [u-blox NEO-6 data sheet](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf)

## Bring-up order

1. Keep motors and servos unpowered for the first boot. Check rail voltages, USB diagnostics, controller and rover IMU identities, and every I²C address.
2. On the controller, hold it neutral with both sticks released during startup. Serial `c` recalibrates neutral tilt and joystick centers. At 115200 baud, send `t`, sweep both sticks slowly to all endpoints, then send `t` again within 30 seconds. Successful limits are saved on the handset. `s` cancels and locks drive. Release both sticks before recovering arm control.
3. Turn on the fitted features in `RoverOptions.h` once their wiring is verified. Check each reading and unplug each sensor separately while stationary to confirm that its HUD status expires.
4. Verify the camera board. If it matches AI-Thinker, set `AURORA_CAMERA_AI_THINKER` to 1 in `CameraFirmware.cpp`. Use regulated 5 V to its verified 5V input and GND. For a 3.3 V USB-UART adapter, cross TX/RX at the camera's U0R/U0T. Ground IO0 while resetting into download mode, then release it and reset to run.
5. Run the rover AP, pair the controller and verify the unchanged command/feedback link before enabling actuator rails. The camera joins the AP as a third node and provides `192.168.4.30/capture` over Wi-Fi. Test the video view and disconnect/reconnect behavior while watching the motion HUD.
6. Test low-duty motor direction, lift each track for encoder sign checks, and confirm servo endpoints one joint at a time. Capture the CI1302 UART frames, check stop on loss of the controller link, then proceed to floor tests.

Protocol v4 keeps its 36-byte control packet on UDP 4210 and 50-byte feedback on 4211. The voice extension keeps its 18-byte command and 176-byte telemetry layouts on UDP 4212/4213. The same extension socket carries the 38-byte diagnostics packet and a new 21-byte retreat authorization packet with a CRC, session, sequence and one-shot lease ID. Older firmware discards the extra packet by length.

## Build verification

The following profiles compiled, linked and produced firmware images with Arduino-ESP32 3.3.12:

- Single-file controller and rover for ESP32-S3 with 16 MB flash and octal PSRAM, using Wi-Fi and optional RF24 1.6.2. The tested controller uses ST7796S and JPEGDEC 1.8.5.
- A separate rover build enabling all sensors, voice motion, turn comparison and thermal-plus-gas retreat using temporary test-only calibration values.
- The unchanged classic ESP32-CAM sketch has a v2.5 build with the AI-Thinker profile enabled and one camera buffer.

Detector checks with simulated timestamps passed for combined heat and gas, repeated samples, recovery, a single hot pixel and stale gas.

These are software build results. The physical 3.5-inch driver and camera model, sensor operation, motor and servo commissioning, and the loaded 1 m, 90° and retreat tests remain to be verified on the fitted equipment.
