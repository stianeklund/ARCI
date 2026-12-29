# MultiEncoderHandler

Coordinates multiple rotary encoders from both direct GPIO and I2C sources.

## Purpose

Manages five encoders: RF gain, AF gain, multi-knob, and two additional EC11E encoders. Provides unified callback interface for rotation and switch events.

## Supported Encoders

1. **RF_GAIN**: EC11E #1 Axis 1 (I2C via PCF8575)
2. **AF_GAIN**: EC11E #1 Axis 2 (I2C via PCF8575)
3. **MULTI_KNOB**: Multi-purpose knob (direct GPIO)
4. **EC11E2_ENC1**: EC11E #2 Axis 1 (I2C via PCF8575) - IF Shift or High Cut
5. **EC11E2_ENC2**: EC11E #2 Axis 2 (I2C via PCF8575) - Low Cut or Filter Width

## Features

- Mixed GPIO and I2C encoder support
- Default callbacks for RF/AF gain control
- Mode-aware filter controls (IF shift for CW, cut filters for SSB)
- Switch press callbacks for all encoders
- RadioManager integration for direct state updates

## Usage

```cpp
radio::RadioManager radioManager(radioSerial, usbSerial);
MultiEncoderHandler encoders(&radioManager);

// Initialize
encoders.initializeDirectEncoders();
encoders.initializeI2CEncoders(&pcf8575);

// Use default callbacks (RF/AF gain, filter controls)
encoders.configureDefaultCallbacks();

// Or custom callbacks
encoders.setEncoderCallback([](EncoderId id, int32_t delta) {
    // Handle rotation
});
```

## Default Behavior

- **RF_GAIN**: Adjusts RF gain (0-255)
- **AF_GAIN**: Adjusts AF gain, switch toggles mute
- **MULTI_KNOB**: Sends CH0/CH1 commands
- **EC11E2_ENC1** (SHIFT): IF Shift (CW/CW-R) or High Cut (SSB/FM/AM)
- **EC11E2_ENC2** (WIDTH): Low Cut (SSB/FM/AM) or Filter Width (CW/FSK)

MULTI_KNOB adjusts any open value popup, and its switch closes it.

### MULTI menu on the SHIFT/WIDTH knob

| State | SHIFT | WIDTH | Push |
|---|---|---|---|
| Normal | Filter | Filter | Opens the menu |
| RIT or XIT on | Offset, 10 Hz per click | Filter | Opens the menu |
| Menu open | Changes the value | Picks the item | Closes the menu |

- Holding the knob for 0.5 s centres the IF shift (CW/CW-R), sets the filter to the radio's
  default (SSB/AM) or toggles FM normal/narrow. With the menu open a hold only closes it.
- The menu opens on the item shown last, also when a panel key opened that one. It offers what
  applies: output power, TX monitor (not in CW), keying speed and carrier level (CW), and the
  NR, NB, manual notch and speech processor levels while those are on (`MultiMenu.cpp`).
- Power moves 1 W per click when the radio's menu 54 (Power Fine) is on, else 5 W. Power in 1 W
  steps, notch, carrier and processor levels move faster when the knob is turned fast.
- It closes 5 s after an item opened or its value was last turned.
- For 300 ms after a click of one half the other half is ignored, as the two can drag each
  other along. Both are ignored while the knob is pushed down.

### The display on the SHIFT/WIDTH knob

While the settings or a strip (the choices of NR, MODE and so on) of ARCI-Display are open the knob
works there, also with the radio off. The display then draws the bar that shows where the knob is and
decides what each event does.

- The display sends `UISN1;` when its settings open, or `UISN2;` when a strip opens, and again about
  every 2 s, and `UISN0;` when it closes. After 5 s without them the knob is the filter again.
- In a strip SHIFT still turns a value that is open here, such as the NR level. The display opens the
  one that belongs to the strip. Without an open value SHIFT goes to the display too.
- ARCI sends `UIKNW+1;` or `UIKNW-1;` for WIDTH, `UIKNS+1;` or `UIKNS-1;` for SHIFT (1 to 9 clicks),
  `UIKNP;` for a push and `UIKNH;` for a hold of 0.5 s. These also pass while `UIDE0` is in force.
- The panel lock blocks the knob here too.

## Dependencies

- SimpleQuadratureEncoder (GPIO encoders)
- PCF8575Handler (I2C encoders)
- RadioManager (state access)
