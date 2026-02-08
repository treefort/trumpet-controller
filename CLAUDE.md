# Trumpet Controller

ESP32-based controller that reads 3 analog hall-effect sensors (trumpet valve positions), maps them through inverse-circular easing, and drives 3 closed-loop stepper motors to match.

## Hardware

- **MCU**: ESP32-D0WD-V3 (ESP32 Dev Module), 240MHz dual-core
- **Stepper drivers**: Closed-loop, PUL/DIR/ENA interface
- **Sensors**: 3x hall-effect analog sensors on ADC1 pins (GPIO 36, 39, 34)
- **Travel**: 200 steps per valve = 180° rotation at 400 steps/rev

### Pin Map

| Function | Valve 1 | Valve 2 | Valve 3 |
|----------|---------|---------|---------|
| PUL      | 25      | 23      | 17      |
| DIR      | 26      | 22      | 16      |
| ENA      | 27      | 31      | 15      |
| ALM      | 33      | 30      | 8       |
| Analog   | 36      | 39      | 34      |

### Wiring Notes

- Run separate ground wires from each hall-effect sensor back to ESP32 (star topology, not daisy-chained)
- Keep analog signal wires physically separated from stepper pulse/power wires to reduce EMI
- Twisted pairs for analog signal + ground help reject magnetic coupling
- 100nF ceramic cap from each analog input to GND at the ESP32 for high-frequency noise rejection

## Build & Upload

### Prerequisites

1. **Arduino CLI** — install from https://arduino.github.io/arduino-cli/ (or use the one bundled with Arduino IDE 2.x)

2. **ESP32 board core**:
   ```
   arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
   arduino-cli core install esp32:esp32
   ```

3. **USB serial driver** — check the USB-to-serial chip on your board:
   - CP2102: Silicon Labs driver (most common on DevKit v1)
   - CH340: WCH driver
   - Windows usually auto-installs these; if the board doesn't appear as a COM port, install manually

### Compile

```
arduino-cli compile --fqbn esp32:esp32:esp32 .
```

### Upload

```
arduino-cli upload --fqbn esp32:esp32:esp32 --port COMx .
```

Replace `COMx` with your actual port (check Device Manager or `arduino-cli board list`).

## Architecture

- **Hardware timer ISR** (50µs / 20kHz) generates step pulses independently of the main loop using direct GPIO register writes
- **Main loop** samples analog inputs at 200Hz (5ms), applies EMA filtering (alpha=0.7), maps through inverse-circular easing, and sets target step positions
- **Acceleration ramp** starts at 2500 steps/sec, reaches 5000 steps/sec max in ~1.5ms

## Tuning

| Constant | Default | Purpose |
|----------|---------|---------|
| `VALVE1_ADC_MIN` | 1580 | ADC reading when valve 1 is fully released |
| `VALVE2_ADC_MIN` | 1650 | ADC reading when valve 2 is fully released |
| `VALVE3_ADC_MIN` | 1650 | ADC reading when valve 3 is fully released |
| `VALVE_ADC_MAX` | 2500 | ADC reading when any valve is fully pressed |
| `EMA_ALPHA` | 0.7 | Input filter responsiveness (higher = faster, noisier) |
| `ANALOG_INTERVAL_MS` | 5 | Input sampling period in ms |
| `PULSE_LOW_MIN` | 2 | Min low ticks = max speed (5000 steps/sec at 2 ticks) |
| `PULSE_LOW_START` | 6 | Starting low ticks = initial speed (2500 steps/sec) |
