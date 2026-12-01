# Bring-up and commissioning

Use the [wiring guide](Wiring.md), [wiring workbook](Wiring.xlsx) and [bill of materials](BOM.md) before applying power. The v2.6 firmware has three separate sketches. Start with the motor and servo supplies disconnected.

## 1. Build the correct profiles

| Node | Arduino board and options | First setup |
| --- | --- | --- |
| Handheld | **ESP32S3 Dev Module**, 16 MB flash, OPI PSRAM | Default transport is Wi-Fi. Match the connected displays. Set `AURORA_BIG_SCREEN=0` while the large panel is unidentified or disconnected. Enable profile `1` for confirmed SPI ST7796S or `2` for confirmed SPI ILI9341. Disable other disconnected optional peripherals in `ControllerExtension.h`. |
| Rover | **ESP32S3 Dev Module**, 16 MB flash, OPI PSRAM | Keep `imuEnabled`, `bmeEnabled`, `amgEnabled`, `gpsEnabled` and `headlightsEnabled` at their defaults until each module is wired and verified. Leave `voiceDistancesCalibrated` and `thermalGasRetreatEnabled` off during initial checks. |
| Camera | **AI Thinker ESP32-CAM** only after a board match | Set `AURORA_CAMERA_AI_THINKER=1` for a confirmed AI-Thinker board. Confirm the camera ribbon and regulated board supply. Download mode uses IO0 grounded at reset. Release IO0 and reset after uploading. |

The release was built with **Arduino-ESP32 3.3.12**. Keep every sketch's sibling files in its folder. The main `.ino` filename must match the folder. Controller libraries are Adafruit GFX, BusIO, GC9A01A, and ST7735 and ST7789 Library. The ST7796S profile also needs a version exporting `Adafruit_ST7796S.h`. Install Adafruit ILI9341 for profile 2 and JPEGDEC for camera viewing. Rover libraries include Adafruit BME680 and Unified Sensor. The optional matched radio build needs RF24. Keep `AX_USE_RF24=0` on both S3s for the first integration.

## 2. Verify the unpowered harness and logic rails

1. Disconnect the motor supply and PCA9685 servo V+. Confirm continuity, polarity, common signal ground, and the correct GPIO labels on both boards.
2. Power the logic only. Use a meter to verify the regulated rails and the actual logic levels, including I²C pull-up voltage and UART transmit voltage. Check the fitted battery, motor driver and converters against their ratings before connecting actuator power. A standard 4.20 V-per-cell 3S pack reaches 12.6 V at full charge.
3. Open Serial Monitor at **115200 baud**. Match the S3's **USB CDC On Boot** option to the USB port in use. If running a scanner, upload the final production sketch again after the checks.

## 3. Scan the buses and resolve missing devices

| Bus | Pins and rate | Expected or observed |
| --- | --- | --- |
| Handheld tilt IMU | SDA GPIO8, SCL GPIO9, 100 kHz | An MPU-family device should respond at `0x68` or `0x69`. Check WHO_AM_I register `0x75`. |
| Rover arm | SDA GPIO17, SCL GPIO18, 100 kHz | Observed `0x40` with MODE1 `0x21`, MODE2 `0x04`, PRE_SCALE `0x79`, SLEEP clear. Observed `0x70` corresponds to the PCA9685 All Call address. |
| Rover sensors | SDA GPIO1, SCL GPIO2, 100 kHz | Observed MPU-6500 at `0x68`, WHO_AM_I `0x70`, and BME68x at `0x77`, chip ID `0x61`, variant `0x01`. The expected Grid-EYE reply at `0x69` was absent. |

The last two rover scans reported no other I²C errors. Test the Grid-EYE by itself on GPIO1/2 with verified power and ground. Check both `0x68` and `0x69`. The MPU and Grid-EYE can select the same address, so verify their straps individually before reconnecting both. A bus ACK establishes communication with a device at that address. [NXP PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) · [Panasonic Grid-EYE](https://industry.panasonic.eu/products/components/sensors/ir-thermophile-array-sensor-grid-eye)

The arm was reported stationary when battery-powered. The latest scan confirms that its PCA9685 logic is communicating at the firmware address. Before the powered joint test, check ground continuity, connector orientation and the active-low OE level. Measure servo V+ at the board under load during commissioning.

## 4. Check the handheld and wireless links

1. Start the handheld stationary with both sticks released. Serial command `c` recalibrates neutral tilt and joystick centers. Send `t`, sweep both sticks to their endpoints, and send `t` again within 30 seconds to save the limits. Serial `s` stops and locks drive.
2. Start the rover access point, pair the handheld and confirm command and feedback exchange with the actuator supplies still disconnected. Set matching Wi-Fi credentials across the three nodes. Validate the display and motion-link timeout before adding video.
3. Add the verified camera node. Confirm its `/capture` endpoint, then test handheld camera and thermal switching and stale-data behavior on disconnect and reconnect. Test the CI1302 UART at 115200 8N1 and check the actual wake and Stop frames.
4. Enable the rover's optional peripherals individually as they pass identity, wiring and signal checks. Keep Grid-EYE disabled until it responds independently. Verify the temperature, humidity, pressure and gas trend, a moving thermal target, and a GPS fix outdoors. Use the GPS for location reporting.

## 5. Commission motion

1. Support the chassis with the tracks clear of the floor. Verify both motor directions at low demand, encoder direction on each side, and Stop and link-loss behavior. Restore servo power separately and test each joint's safe travel.
2. Mark each sprocket and count ten physical output revolutions. Enter each side's measured x4 counts per revolution and forward sign. Then measure the counts per metre separately over a loaded floor run. Keep the estimated track geometry as a starting reference.
3. Verify the rover IMU mounting and clockwise sign. Repeat externally measured clockwise and counterclockwise pivots. Use the optional per-direction track cross-check only after measuring it on the intended surface.
4. Enable `voiceDistancesCalibrated` after entering the measured values. Say “Hi Aurora,” then hold both joystick buttons for one second with the handheld neutral to authorize the current voice session. Test Stop before trying the **1.00 m** and relative **90°** commands on a marked, clear course. Record actual stopping distance, angle, overshoot, surface and load. The firmware targets those values using encoder and gyro feedback.

## 6. Validate alerts before enabling retreat

Start parked in clean air. Let the gas sensor establish its baseline. With the two sensors enabled, verify the alert in an alert-only profile. The BME688 contribution is a change in raw gas resistance relative to that baseline. The thermal contribution is a persistent cluster of hot Grid-EYE cells. Leave automatic movement disabled until both sensing and calibrated reverse have passed supervised checks. [Bosch BME688](https://www.bosch-sensortec.com/en/products/environmental-sensors/gas-sensors/bme688)

Enable `thermalGasRetreatEnabled` only on a calibrated and supervised rover. The available sensors face forward, so the operator checks rear clearance for one metre of reverse travel plus stopping margin. Wait for **REFLEX READY**, then long-press the green button for at least two seconds and release, or send `h`. Confirm **RETREAT ARMED** and keep the handheld neutral. Arm is one-shot and lasts up to 25 seconds. Test cancellation with Stop, the joystick-button chord and link loss on a controlled course.

The release has firmware build checks and simulated detector checks. Bench images and bus scans establish specific hardware observations. Loaded 1 m, 90° and retreat accuracy, the large-panel controller and the camera variant remain to be verified on the assembled equipment.
