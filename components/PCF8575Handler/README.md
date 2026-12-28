# PCF8575Handler

Driver for PCF8575 I2C 16-bit GPIO expander with interrupt support.

## Purpose

Provides 16 additional GPIO pins over I2C for button inputs, LED outputs, or general-purpose I/O. Used to expand the ESP32's limited GPIO count without additional wiring complexity.

## Features

- **16-bit I/O**: 16 bidirectional GPIO pins (P00-P17)
- **Input reads**: full-port read plus per-pin change callback
- **Interrupt support**: INT pin triggers on any input change
- **Quasi-bidirectional**: No direction register, pins are input by default
- **I2C interface**: Up to 400 kHz, address 0x20-0x27

## Hardware

- **Device**: PCF8575 or PCF8575C
- **Pins**: 16 quasi-bidirectional I/O
- **Address**: 0x20-0x27 (configurable via A0-A2)
- **Voltage**: 2.5V to 5.5V
- **Current**: 25mA per pin

## Usage

```cpp
#include "PCF8575Handler.h"

PCF8575Handler gpio(0x20, PIN_PCF8575_INT);

// Optional: route through a TCA9548 I2C multiplexer channel
gpio.setMuxChannel(&tca9548, TCA9548_CHANNEL_PCF8575);

// Initialize on an existing I2C master bus
gpio.initialize(i2cBusHandle);

// Read all 16 inputs at once
uint16_t inputs = 0;
gpio.readAllPins(inputs);

gpio.setCallbacks(
    // Interrupt-driven change reports, one call per changed pin
    [](uint8_t pin, bool level) { /* decode encoder edges */ },
    // At least every POLL_INTERVAL_MS with the last read pins
    [](uint16_t pins) { /* debounce switches, detect holds */ });
```

Contact bounce is not filtered here. MultiEncoderHandler's quadrature decoder
and detent accumulator filter encoder bounce, and its PushSwitch debounces the switches.

## Common Applications

- **Button matrices**: Row/column scanning
- **LED arrays**: Indicator lights
- **Relay control**: Switch external devices
- **Encoder inputs**: Additional rotary encoders

## Dependencies

- ESP-IDF I2C driver
- ESP-IDF GPIO (for interrupt pin)

## Configuration

Set I2C bus number, device address, and interrupt GPIO in constructor.

## Design Notes

- Quasi-bidirectional: outputs must be written high before reading
- Interrupt pin goes low on any input change (requires readPort() to clear)
- No internal pull-ups: external resistors required for button inputs
- Thread-safe with I2C bus locking
