## EncoderHandler Class Documentation

This class provides functionality for reading and interpreting signals from a rotary encoder. It's designed to work with
ESP32 microcontrollers and integrates with the RadioManager for frequency tuning control.

I spent a LOT of time trying to find a solid "solution" for this considering we're working with latency.
There are some specific "workarounds" here where we modify the frequency and pass it directly to consumers like the display.
This allows the display to get a fast update while the radio is still processing the frequency change, but it also can
cause oddities where the display doesn't always match the radio's frequency.

**Purpose:** To read the position of a rotary encoder, process movement with acceleration, and send 
frequency commands to the radio through the CAT interface.

### Class Overview

The `EncoderHandler` class manages the hardware interaction with a rotary encoder (two GPIO pins) and processes its
signals to determine direction and magnitude. It then sends frequency commands to the radio through the RadioManager
based on the encoder's movement. It includes speed-based acceleration and update-rate controls.

My goal is to try to make this class even more simple and flexible than it is currently, but the current implementation
works well or my use case.

### Configuration Options (Kconfig)

All options live under `idf.py menuconfig → Encoder Handler Options`.

- `ENCODER_ACCEL_ENABLE` (default y): pick the step size from five speed bands
  (thresholds 0.3/0.8/1.5/2.5 revolutions per second, hard-coded). When off,
  every pulse moves the radio's own step (10 Hz, or 1 Hz with FINE; AM/FM ×10).
- `ENCODER_BAND_HYSTERESIS_PERCENT` (0–50, default 20): downshift hysteresis
  between speed bands.
- `ENCODER_LIVE_UPDATE_INTERVAL_MS` (5–100, default 15): live update cadence
  while turning.
- `ENCODER_FINAL_UPDATE_DELAY_MS` (10–200, default 50): delay after the last
  movement before the final update is sent.
- `ENCODER_MIN_STEPS_THRESHOLD` (0–10, default 1): minimum logical pulses
  before an update.
- `ENCODER_VERBOSE_LOGS` (default n): detailed encoder logging.
- `ENCODER_RADIO_USE_RELATIVE_CMDS` (default n): send `UP`/`DN` to the radio
  instead of absolute `FA`/`FB`.

Fixed in code: the encoder is a 250 pulses-per-revolution optical encoder
(`PULSES_PER_REV`), decoded in 4x quadrature by the PCNT peripheral with a
10 µs glitch filter.

### Constructor:
`EncoderHandler(gpio_num_t pinA, gpio_num_t pinB, radio::RadioManager* radioManager)`

* **`pinA`**: The GPIO pin connected to the 'A' signal of the rotary encoder.
* **`pinB`**: The GPIO pin connected to the 'B' signal of the rotary encoder.
* **`radioManager`**: A pointer to the RadioManager instance for sending frequency commands.

The constructor initializes member variables and prepares the encoder for use. It's crucial that you pass a valid 
`RadioManager` instance; otherwise, the class won't be able to send frequency updates.

### Public Methods:

* **`setup()`**:
    * Configures the specified GPIO pins (`pinA`, `pinB`) as inputs with pull-up resistors (no GPIO interrupts).
    * Creates and starts a PCNT unit that counts quadrature edges in hardware.
    * If PCNT setup fails, the error is logged and the knob stays inert.

* **`start()`**:
    * Creates and starts the encoder processing task with high priority (10).
    * The task runs continuously to process encoder movements and send frequency updates.

* **`stop()`**:
    * Stops the encoder processing task gracefully.
    * Cleans up resources and resets the task handle.

* **`task()`** (called internally by the FreeRTOS task):
    * Core processing function that handles encoder position changes.
    * Implements the configurable step threshold, timing intervals, and acceleration.
    * Calculates frequency changes based on encoder movement and current VFO.
    * Sends `FA` or `FB` commands to the radio through RadioManager when thresholds are met.
    * Manages tuning state flags to coordinate with other components (display suppression, etc.).

### Key Features:

* **Hardware decoding:** PCNT counts A/B quadrature edges with a glitch filter; no GPIO ISR
* **Periodic sampling:** The task reads the PCNT count at least every 50 ms
* **Configurable sensitivity:** Adjustable step threshold prevents accidental changes
* **Smart acceleration:** Speed-aware step sizing for efficient frequency tuning  
* **VFO awareness:** Automatically targets the correct VFO (A/B) based on radio state
* **Transverter support:** Handles frequency offsets for transverter operation
* **Task-based:** Runs in dedicated FreeRTOS task for non-blocking operation

### Usage Example:

```c++
// Assuming you have RadioManager initialized...
radio::RadioManager radioManager;

EncoderHandler encoder(GPIO_NUM_2, GPIO_NUM_4, &radioManager);

void setup() {
    encoder.setup();  // Configure GPIO pins and interrupts
    encoder.start();  // Start the encoder processing task
}

// The encoder runs autonomously in its own FreeRTOS task
// No manual polling required - frequency updates are sent automatically
```

### Important Notes:

* **RadioManager Dependency:** The `EncoderHandler` *requires* a valid `RadioManager` instance to function correctly.
  Make sure you initialize it before creating an `EncoderHandler`.
* **Pin Connections:** Ensure that the encoder's 'A' and 'B' signals are connected to the specified GPIO pins (`pinA`,
  `pinB`). The class automatically enables pull-up resistors on these pins.
* **Configuration:** Use `idf.py menuconfig` to adjust acceleration and update timing.
* **VFO Integration:** The encoder automatically detects the active VFO (A or B) and sends the appropriate `FA` or `FB`
  commands. It tunes the RX VFO when receiving and the TX VFO when transmitting, ensuring the encoder always controls the VFO that's actually in use.
* **Acceleration:** Discrete speed bands pick the step size from turning speed (see Kconfig above).
* **Coordination:** The encoder sets tuning state flags that other components (like display handlers) use to suppress
  conflicting updates during active tuning.

This documentation provides guidance for using the `EncoderHandler` class in your ESP32 radio control projects. 
Configure the Kconfig options to match your specific encoder hardware and tuning preferences.
