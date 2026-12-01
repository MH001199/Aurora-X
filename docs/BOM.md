# Bill of materials

Aurora X uses three independently flashed nodes. The handheld and rover each use an ESP32-S3 N16R8. A separate ESP32-CAM joins the rover network and serves visible-light images directly to the handheld.

This inventory combines the hardware reference dated 28 November 2026, builder photographs, rover I²C scan results, and the v2.6 firmware. Photographs show the assembly and interface layout. Scan results confirm the listed bus responses. Items marked **reported** or **candidate** still require the fitted module label and electrical ratings before replacing or powering hardware. See the [wiring guide](Wiring.md) and [wiring workbook](Wiring.xlsx).

## Handheld controller

| Qty | Item | Role and identification |
| ---: | --- | --- |
| 1 | ESP32-S3 N16R8 development board | Handheld processor. The reported module has 16 MB flash and 8 MB octal PSRAM. |
| 2 | QYF B60 dual-axis joystick modules | Reported. J1 controls shoulder and elbow, with its button closing the gripper. J2 controls base and wrist rotation, with its button opening the gripper. |
| 1 | MPU-9250/6500-family IMU breakout | Handheld tilt steering. Identify this chip separately from the rover MPU. |
| 1 | 1.28 in GC9A01, 240 × 240 | Round motion display, local and rover attitude, track telemetry and alerts. |
| 2 | 1.69 in ST7789V3, 240 × 280 | Reported. One screen shows the arm and the other shows environmental telemetry. |
| 1 | 3.5 in TFT | Camera, thermal and GPS display. Verify the controller IC and connector. Firmware offers a provisional SPI ST7796S profile and a separate SPI ILI9341 profile. |
| 1 | Yahboom CI1302 voice module | Offline recognition over UART. A YB-MA301-V1.0 board was previously recorded. Verify the actual revision and transmit logic level. |
| 1 | Green momentary button | Short press and release changes camera/thermal view. A long release can request or cancel an optional retreat. |
| 1 | Controller enclosure assembly | The builder photos show the four displays, joysticks and voice board with the cover removed and installed. A red button is visible. Its electrical function has no verified v2.6 assignment. |

The reported handheld power concept uses a protected 1S lithium cell, charging with a suitable power path, and a regulated supply sized for the displays, voice board and ESP32-S3. The cell, charger and converter models and their load ratings require independent verification.

## Tracked rover

| Qty | Item | Role and identification |
| ---: | --- | --- |
| 1 | ESP32-S3 N16R8 development board | Rover processor and Wi-Fi access point. |
| 2 | GB37-52 encoder gearmotors | Reported labels give 12 V and 76 RPM. A/B Hall encoders are integrated. Measure gearbox-output counts per revolution for each side. |
| 1 | MD-AT8236-class dual H-bridge board | Reported family. Verify the actual revision, motor supply limit and current rating before applying the battery. |
| 1 set | Dual tracks and drive sprockets | The builder reports 450 mm opened-out track length, 55 teeth and a 20-tooth, 55 mm outside-diameter drive sprocket. |
| 1 | PCA9685 16-channel PWM board | Firmware uses channels 0–4. The arm logic bus responded at `0x40` with a compatible register pattern, and at the common `0x70` All Call address. |
| 5 | MG995-class metal-gear servos | Reported. Base, shoulder, elbow, gripper and wrist rotation. Verify the permitted voltage, peak current and physical travel of the fitted units. |
| 1 | MPU-6500 IMU breakout | Rover sensor bus responded at `0x68` with WHO_AM_I `0x70`. |
| 1 | Bosch BME688-family breakout | Rover sensor bus responded at `0x77` with chip ID `0x61` and high-gas variant `0x01`, consistent with the reported module. Measures temperature, relative humidity, pressure and a raw gas-resistance trend. |
| 1 | Panasonic AMG88xx Grid-EYE | Reported AMG8831 or AMG8833. The firmware expects the 8 × 8 array at `0x69`. The separate bench image shows a rendered thermal grid, and the latest integrated rover scan had no response at `0x69`. Verify the fitted breakout independently. |
| 1 | GY-NEO6MV2/NEO-6M-class GPS breakout | Reported. Outdoor position and fix diagnostics over UART. Confirm the fitted breakout supply and UART logic. |
| 3 | Front LEDs and a suitable external driver | Reported LEDs. Fit current limiting for the actual LED type. |
| 1 | Rover battery pack | Reported 3S, 11.1 V nominal, 5.2 Ah. Confirm chemistry, connector, charger, low-voltage protection and charging requirements on the actual pack. |
| 2 | Logic/camera and servo buck converters | MP1584-class and XL4016-class boards are candidates. Verify their labels, installed rail settings and current capacity under load. |
| 1 set | Distribution and mechanical hardware | Chassis, arm frame, gripper, mounting hardware, connectors and wiring, plus suitable overcurrent protection and a power disconnect. |

## Separate camera and optional radio

| Qty | Item | Role and identification |
| ---: | --- | --- |
| 1 | Classic ESP32-CAM and camera sensor | On-rover visible-light node. The source includes an AI-Thinker profile. Confirm the board variant and camera connector first. |
| 2 optional | nRF24L01+-compatible modules with matching antennas | One per ESP32-S3 for the optional RF24 control profile. Verify the photographed module type, connector and rated supply. Camera traffic and auxiliary telemetry continue over Wi-Fi. |

Platform and component references. [Espressif ESP32-S3-WROOM-1 and WROOM-1U](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) · [NXP PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) · [Bosch BME688](https://www.bosch-sensortec.com/en/products/environmental-sensors/gas-sensors/bme688) · [Panasonic Grid-EYE](https://industry.panasonic.eu/products/components/sensors/ir-thermophile-array-sensor-grid-eye) · [u-blox NEO-6](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf)
