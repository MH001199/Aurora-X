# Aurora X v2.6 wiring

These tables describe the released GPIO assignments. [Wiring.xlsx](Wiring.xlsx) has the same pin plan grouped for assembly and includes observed I²C results. Confirm each breakout's voltage and connector labels against the [parts list](BOM.md).

## Controller ESP32-S3 wiring

| Component | Module pin → S3 GPIO or rail |
| --- | --- |
| Joystick 1 | VRx → **4** shoulder, VRy → **5** elbow, SW → **10** close. Power → 3.3 V, GND → GND. |
| Joystick 2 | VRx → **6** base, VRy → **7** wrist rotation, SW → **11** open. Power → 3.3 V, GND → GND. |
| MPU-9250/6500 | SDA → **8**, SCL → **9**, VCC and NCS → 3.3 V on the known blue breakout, GND → GND. Test the existing AD0 strap and address with the optional signals disconnected. |
| All four SPI displays | SCL/SCK → **12**, SDA/MOSI → **13**, GND → GND. |
| Round GC9A01 | CS → **15**, DC → **16**, RST → **17**. Use the verified breakout supply. |
| Arm ST7789 | CS → **18**, DC → **21**, RES → **14**. Use the verified breakout supply and backlight connection. |
| Environmental ST7789 | CS → **38**, DC → **39**. Use the verified breakout supply and backlight connection. Active-low RES stays at the specified high logic level for software reset. Check GPIO38 against any onboard RGB LED on the exact S3 revision. |
| 3.5-inch TFT SPI header | CS → **40**, DC → **39**, SDA-O left open. Active-low RST stays at the specified high logic level for software reset. Match VCC and BL to the verified breakout ratings. |
| Green view button | C → **GND**, NO → **GPIO1**, NC left open. Short press and release toggles Thermal and Camera. Hold for two seconds and release to request or cancel a retreat. Startup is Thermal. |
| CI1302 | Voice TX → **47** (S3 UART RX, 115200 8N1), GND → GND. Use the module's rated supply, and verify that UART TX is 3.3 V-compatible. |
| Optional nRF24L01+ | SCK → **12**, MOSI → **13**, MISO → **2**, CSN → **41**, CE → **42**, 3.3 V from a suitable supply, GND → GND. |

The large TFT defaults to its provisional SPI ST7796S 320 × 480 profile. Confirm the rear pin labels, breakout voltage and panel driver before attaching it. Set `AURORA_BIG_SCREEN=0` in `ControllerExtension.h` while it is disconnected, or `2` for a confirmed SPI ILI9341. The nRF24 antenna extends only the separate RF24 link. It has no electrical connection to the ESP32 Wi-Fi antenna.

## Rover ESP32-S3 wiring

| Component | Module pin → S3 GPIO or rail |
| --- | --- |
| Left motor bridge | AN1 → **4**, AN2 → **5**. Connect the left motor to the bridge's motor outputs. |
| Right motor bridge | BN1 → **6**, BN2 → **7**. Connect the right motor to the bridge's motor outputs. |
| Left encoder | A → **10**, B → **11**. Hall encoder supply → 3.3 V, GND → GND, after matching the connector pin labels. |
| Right encoder | A → **12**, B → **13**. Hall encoder supply → 3.3 V, GND → GND, after matching the connector pin labels. |
| PCA9685 | SDA → **17**, SCL → **18**, logic VCC → **3.3 V**, GND → GND, address **0x40** with the existing OE wiring. Servo V+ gets the separate regulated servo rail. |
| Rover MPU, Grid-EYE and BME688 | SDA → **1**, SCL → **2** on `Wire1`. Target MPU **0x68**, thermal **0x69** and BME **0x77**. Check each device alone for address or ID, then combine on a 3.3 V I²C bus. |
| NEO-6M GPS | GPS TX → **16** (S3 UART RX) at 9600 by default. Verify breakout supply and logic levels. Share GND. |
| Three front LEDs | **21** → gate/input of a suitable external driver. Use a common ground and correct current limiting for each LED type. |
| Optional nRF24L01+ | SCK → **39**, MOSI → **41**, MISO → **42**, CSN → **40**, CE → **47**, 3.3 V from a suitable supply, GND → GND. |

PCA9685 channels 0–4 are base, shoulder, elbow, gripper open/close, and wrist rotation. The inherited command angles are 0° open and 110° closed. Verify physical travel on the current MG995s. Confirm current capacity, logic levels, battery and driver ratings with the actual parts. In particular, verify that the motor driver can take a fully charged 3S pack at 12.6 V plus supply transients before wiring it directly to that pack.

The supplied Hall encoder drawing gives this PH2.0 connector order. Use the PCB pin-1 mark and count along the board connector. The seller says harness colors and order can vary.

| PH2.0 pin | Function | Left motor assembly | Right motor assembly |
| --- | --- | --- | --- |
| 1 | M+ | Left bridge motor output | Right bridge motor output |
| 2 | Encoder VCC | 3.3 V | 3.3 V |
| 3 | A | GPIO10 | GPIO12 |
| 4 | B | GPIO11 | GPIO13 |
| 5 | Encoder GND | Common GND | Common GND |
| 6 | M− | Other left bridge motor output | Other right bridge motor output |

## ESP32-CAM

Verify the camera board variant and pin map before enabling its profile. The AI-Thinker profile uses its own camera GPIO while the node connects to the rover over Wi-Fi. For a verified AI-Thinker board, use the board's regulated 5 V input and GND. See [camera setup](Firmware-v2.6.md#bring-up-order).
