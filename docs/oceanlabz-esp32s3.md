# OceanLabz ESP32-S3 with ESP-FC

The esp32s3_oceanlabz target uses Betaflight Configurator over USB-UART at 115200. Disconnect the camera ribbon and leave the microSD slot empty before using this pin map.

| Function | GPIO | Setup |
| --- | --- | --- |
| MPU6050 and BMP280 | SDA 16, SCL 15 | Shared 3.3 V I²C. MPU6050 at 0x68. BMP280 at 0x76 or 0x77. |
| Summed PPM receiver | 14 | Enabled by default. Use 3.3 V-compatible signal and common ground. |
| Motor outputs 1–4 | 11, 10, 9, 8 | Verify channel order in Configurator. The ESC protocol starts disabled. Select the protocol supported by your ESCs. |
| USB-UART MSP | RX 44, TX 43 | Use the USB-UART connector on the carrier. |
| Future GPS UART | RX 17, TX 18 | Reserved. Enable a GPS port function only after identifying the module. |
| Discrete status LED | 2 | Uses the existing ESP-FC LED indication. |

The GPIO4 buzzer, onboard addressable RGB, external strip, GPS navigation and compass are inactive in this bench profile. A GPS receiver can be integrated separately. This repository's GPS Rescue guidance is currently log-only.

```powershell
pio run -e esp32s3_oceanlabz
pio run -e esp32s3_oceanlabz -t upload --upload-port COM15
```

Close Mission Planner before opening COM15 with the uploader or Configurator. After flashing, confirm the Setup model follows physical board movement and verify all PPM channels in the Receiver tab. With propellers removed, check receiver-loss behavior, motor order and direction, and the configured ESC protocol before any flight attempt.

The opt-in [field configurator build](oceanlabz-field.md) adds a BOOT-controlled wireless session for observing GPS and drafting routes on a phone or computer.
