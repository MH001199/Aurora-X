# Aurora X engineering notes

Aurora X is a tracked inspection rover with a five-servo arm and a handheld controller. These repository notes summarize the system, firmware lineage and verification evidence. They are intended to accompany the original v2.6 Engineering Report when that document is available.

## Three-node architecture

| Node | Responsibilities |
| --- | --- |
| ESP32-S3 handheld | Tilt steering, two joysticks for the arm, CI1302 voice input, four displays and the operator controls for Stop, camera/thermal selection and optional retreat. |
| ESP32-S3 rover | Two motor output channels, two A/B Hall encoders, PCA9685 and five servos, front LEDs, rover attitude, environmental and thermal measurements, and outdoor GPS telemetry. It hosts the local Wi-Fi network. |
| Separate ESP32-CAM | Captures and serves JPEG images over Wi-Fi. The handheld pulls frames directly from this node. |

The display views are motion and attitude, arm command angles, environmental measurements, and camera/thermal with GPS. Servo feedback represents the most recent commanded angles. The 8 × 8 thermal view renders the 64 measured cells. The BME688 view shows temperature, relative humidity, pressure and a gas-resistance trend referenced to a learned baseline. [Panasonic Grid-EYE](https://industry.panasonic.eu/products/components/sensors/ir-thermophile-array-sensor-grid-eye) · [Bosch BME688](https://www.bosch-sensortec.com/en/products/environmental-sensors/gas-sensors/bme688)

Wi-Fi carries control and feedback in the default profile. The optional paired RF24 profile carries primary control packets over a separate radio link while Wi-Fi continues to serve video and auxiliary telemetry.

## Drive and sensing

The reported track geometry is a 450 mm opened-out belt with 55 teeth and a 20-tooth drive sprocket. If 450 mm spans 55 pitch intervals, one revolution advances about **164 mm** in the no-slip model. The drivetrain estimator uses measured x4 encoder counts per loaded metre for each side. Track slip, deformation and load affect the ground distance.

Voice forward and reverse target **1.00 m**. The rover estimates distance from both encoders and uses gyro heading feedback. A relative **90°** pivot uses the gyro angle and monitors track motion. A calibrated, per-direction track estimate can cross-check the pivot. GPS provides outdoor position and fix diagnostics.

The combined alert requires a persistent front thermal cluster and a sustained drop in heater-valid gas resistance. Optional reverse movement requires completed motion calibration, a stationary rover, a live operator authorization, and a checked rear path. The default release leaves automatic retreat disabled. See [bring-up and commissioning](Bring-up.md) for the arming and stop sequence.

## Firmware lineage

The mechanical and I/O baseline comes from the v2.3 controller/rover pair. The v2.4 work added auxiliary sensing, voice control and the distinct camera node. The v2.4.1 controller revision refined the display and wiring profiles. The v2.5 code added per-track calibration and diagnostic telemetry. The v2.6 release adds a separate, one-shot authorization for an optional heat-and-gas retreat while retaining the v4 control and feedback layouts.

The release targets Arduino-ESP32 3.3.12. Controller, rover and camera are separate Arduino sketches. This repository includes the release sources and build profiles. Verify the physical display driver and camera module before enabling the corresponding profiles.

## Verification record

| Evidence | Result and scope |
| --- | --- |
| Software builds | The release guide records compiled controller and rover profiles, including optional RF24, and a separate rover build with sensors and automated motion enabled using test-only calibration values. The classic camera profile was compiled in the prior release. |
| Detector simulation | Timestamp-driven testing covered combined heat and gas, repeated samples, recovery, a single hot cell and stale gas. |
| Latest rover arm bus | GPIO17/18 responded at `0x40` with a PCA9685-compatible register pattern and at `0x70` via All Call. The builder reported an arm motion issue on battery power. The I²C result confirms the logic connection. Servo supply and joint movement require a separate powered check. |
| Latest rover sensor bus | GPIO1/2 returned an MPU-6500 identity at `0x68` and a BME68x high-gas identity at `0x77`. The combined scan showed no response at the expected Grid-EYE address `0x69`. Retest the thermal module separately. |
| Build photographs | [Controller electronics](../media/controller-electronics.jpg), [controller enclosure](../media/controller-enclosure.jpg), [rover drivetrain](../media/rover-drivetrain.jpg) and [rover with arm](../media/rover-and-arm.jpg) document physical assembly. [Environmental display](../media/environment-hud.jpg) and [thermal display](../media/thermal-hud.jpg) show prototype screen output. |
| Loaded operation | Physical 1 m, 90° and retreat results for the fitted release hardware remain to be measured. |

For assembly details, see the [bill of materials](BOM.md), [wiring guide](Wiring.md) and [wiring workbook](Wiring.xlsx). The underlying evidence is the 28 November hardware reference, v2.6 code and release guide, builder photographs, and the latest rover I²C log.
