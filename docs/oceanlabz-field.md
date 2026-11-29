# OceanLabz ESP32-S3 field configurator

Build the opt-in `esp32s3_oceanlabz_field` target. Use Betaflight Configurator over USB-UART at 115200 for receiver, setup, and tuning. The field profile uses a larger app partition while retaining the existing NVS offsets.

```powershell
python -m platformio run -e esp32s3_oceanlabz_field
python -m platformio run -e esp32s3_oceanlabz_field -t upload --upload-port COM15
```

## First bench session

1. Run on USB with propellers removed and the flight battery disconnected. Release BOOT before powering up.
2. Open the ESP-FC CLI over USB and set `wifi_pass` to a unique 8–32 character password without spaces, then run `save`. Keep this password out of shared CLI dumps.
3. For a compatible u-blox GPS, on the existing 3.3 V UART connect GPS TX to GPIO17 and GPS RX to GPIO18 with common ground. Enable GPS in the Ports and Configuration tabs, or use these ESP-FC CLI settings. Substitute the module's baud for 9600 if needed.

   ```text
   set serial_2 2 9600 0
   set feature_gps 1
   save
   ```

4. After boot, hold BOOT for 2.5 seconds, then release. When the field radios start, the GPIO48 RGB pixel blinks blue-green. Join the **ESP-FC Field** network and open **http://192.168.4.1/** in a phone or computer browser. A BLE scanner can discover the field session by name. The browser uses Wi-Fi for all telemetry and planning.
5. Check the GPS state, satellite count, and position. A valid 3D fix supplies coordinates, altitude above mean sea level, and estimated horizontal accuracy. The north-up plot works offline. The optional OpenStreetMap link requires internet access and sends the coordinates to the map service.
6. Add waypoints by coordinates or copy the current GPS coordinates into the form. The browser stores the draft locally and can import or export version 1 JSON. Relative altitudes are draft values for future use.
7. Hold BOOT again to close the field session. The LED goes dark as the session closes. Verify both radios stop before moving on to normal receiver operation.

Field sessions require a disarmed controller with motor testing stopped. The field target uses the existing PPM setup and disables legacy wireless MSP to avoid competing access points. If the ESP-NOW receiver feature is enabled, the field session refuses to start. Arming and USB motor-test commands are inhibited while the field session owns the radios.

## Flight integration

This firmware provides GPS telemetry and browser-local route drafts. Onboard mission storage and execution, assisted GPS, BLE configuration, altitude/position hold, takeoff, landing, and return-to-launch are pending. The existing GPS Rescue implementation records decisions for bench evaluation. See [GPS Rescue](gps-rescue.md).

A lightweight navigation task should first produce bounded position and altitude setpoints in a simulator while ESP-FC continues running the fast stabilization loop. Takeoff, waypoint following, RTL, and landing then need separate validation against GPS loss, invalid home, altitude estimate failure, receiver loss, and pilot takeover. Compare behavior to [ArduPilot Auto](https://ardupilot.org/copter/docs/auto-mode.html) and [ArduPilot RTL](https://ardupilot.org/copter/docs/rtl-mode.html) during that validation.
