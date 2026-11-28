# ESP32-S3 bring-up with PPM, MPU6050 and BMP280

## Choose the firmware for each milestone

| Milestone | Firmware and setup tool | Current status |
| --- | --- | --- |
| Receiver and attitude bench check | ESP-FC with Betaflight Configurator over USB MSP | The repository already includes the PPM decoder, MPU6050 driver and rate controller. ANGLE mode adds accelerometer-based leveling. |
| Barometer and GPS bench check | ESP-FC with Betaflight Configurator and CLI | BMP280 and supported u-blox GPS data can be checked. GPS Rescue guidance is log-only in this fork. |
| Altitude hold, position hold and waypoint missions | ArduCopter with Mission Planner over MAVLink | Exercise these in SITL first. The physical ESP32-S3 target needs a board-specific ArduPilot port and validation. |

## Build and connect the ESP-FC reference target

```powershell
python -m platformio run -e esp32s3 -j 1
```

The environment uses the WEMOS LOLIN S3 Mini board definition and a 4 MB partition layout. The table shows firmware defaults from [TargetESP32s3.h](../lib/Espfc/src/Target/TargetESP32s3.h). Match them against your board schematic before wiring or flashing. Read the current pin settings in CLI with `get pin_` if the board has previously been configured.

| Function | ESP32-S3 GPIO | Hardware check |
| --- | --- | --- |
| Receiver PPM | 6 | Confirm the receiver has summed PPM output and that the signal is 3.3 V compatible. |
| I²C SDA / SCL | 9 / 10 | Use a common ground and pull-ups to 3.3 V. Check both breakouts for onboard pull-ups. |
| GPS UART1 RX / TX | 15 / 16 | GPS TX goes to RX and GPS RX goes to TX. Verify module supply and logic levels from the exact module datasheet. |
| Motor output indices 0–3 | 39, 40, 41, 42 | Confirm that the actual board exposes these GPIOs and that the mixer and ESC protocol match the airframe. |

Keep propellers removed and ESC power disconnected for the initial USB checks. In Betaflight Configurator, save a copy of `dump`, then select the I²C sensor buses and PPM input in the CLI:

```text
set gyro_bus I2C
set gyro_dev AUTO
set baro_bus I2C
set baro_dev AUTO
set feature_rx_serial 0
set feature_rx_ppm 1
save
```

After reconnecting, run `status` and verify the detected gyro, accelerometer and barometer. The BMP280 driver probes 0x76 and 0x77 and expects ID 0x58. Verify the chip before assuming a breakout marked “280” is a BMP280.

Calibrate the accelerometer on a level surface and check that the Setup model follows physical roll, pitch and yaw. In the Receiver tab, check stick directions, channel mapping and the entire mode switch range. Turn off the transmitter with ESC power disconnected and verify that receiver loss triggers the configured failsafe. A receiver that continues to emit apparently valid PPM frames can conceal radio loss, so test its configured loss behavior directly.

After the attitude and receiver checks, identify the GPS model and use the matching UART and baud rate in [GPS Setup](setup.md#gps-setup). For the UART1 wiring above, assign GPS to the port mapped to GPIO 15/16 and remove MSP from that UART. Keep USB MSP available. Confirm a valid fix and document whether the GPS breakout contains a separate compass.

## Mission Planner workflow

In Mission Planner, open **Simulation**, select a multicopter frame, and start ArduCopter SITL. Exercise pilot-controlled Stabilize first, then AltHold and Loiter. In **Plan**, write and read back a small waypoint mission and run it in the simulator. Review recorded mode transitions and simulate GPS degradation and loss of radio before evaluating a physical port. [Mission Planner simulation](https://ardupilot.org/planner/docs/mission-planner-simulation.html) · [SITL parameters](https://docs.ardupilot.org/dev/docs/SITL_simulation_parameters.html)

The upstream ArduPilot `esp32s3devkit` target configures an SPI MPU9250, whereas this hardware uses an I²C MPU6050. Its reference pins also differ from the ESP-FC defaults. Before building a custom target, identify the exact ESP32-S3 board and flash size, the sensor breakout models and bus addresses, and the receiver, GPS and ESC models. Confirm IMU orientation, telemetry transport, receiver loss and the GPS/heading source. [ArduPilot ESP32 documentation](https://docs.ardupilot.org/dev/docs/esp32-autopilot.html) · [ESP32-S3 reference hardware definition](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ESP32/hwdef/esp32s3devkit/hwdef.dat)

Once a board-specific build boots, connect over MAVLink and work through Mission Planner's **Initial Setup → Mandatory Hardware** pages for calibrations, radio input, output assignments, flight modes and failsafes. Verify these on the bench before treating the controller as flight-ready. [Mission Planner Initial Setup](https://ardupilot.org/planner/docs/mission-planner-initial-setup.html)
