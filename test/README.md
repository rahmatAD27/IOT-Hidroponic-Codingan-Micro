# Smart Hydroponic ESP32 — PlatformIO starter refactor

## Files
- `src/main.cpp`: application, tasks, LCD UI, MQTT, sensor and relay handling
- `include/config.h`: pin mapping, calibration and compile-time safety switches
- `include/secrets.h`: WiFi/MQTT credentials (replace placeholders; do not commit secrets)
- `platformio.ini`: PlatformIO ESP32 Arduino environment

## Important before flashing
1. Confirm board model and GPIO map. `RELAY_PIN[]` and button/sensor pins are starter values, not guaranteed to match your hardware.
2. Verify relay active level and water-level switch polarity.
3. Calibrate pH at known buffer solutions and EC with known standard solutions. The included equations are placeholders/approximation, not validated sensor calibration.
4. `ACTUATORS_ENABLED` is false by default. Keep it disabled while testing sensors/MQTT and relay logic.
5. AUTO mode currently intentionally turns relays off because a validated dosing/control algorithm and actuator mapping have not been supplied.
6. For a production design, split modules into `sensor_manager`, `mqtt_manager`, `relay_manager`, and `display_manager` source/header pairs. This starter keeps a single `main.cpp` so it can be compiled and tested as a first migration.

## Build
Open the folder in VS Code with PlatformIO, run **Build**, then **Upload** and **Monitor**.
