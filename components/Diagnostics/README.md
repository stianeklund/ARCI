# Diagnostics

Bench diagnostics: a periodic health report, I2C bus scans, and a button test mode.

## Periodic report

Off by default. Enable `CONFIG_DIAGNOSTICS_REPORT_ENABLE` (menuconfig → Diagnostics).
When it is on, `Diagnostics::start()` creates a low-priority task that logs at INFO every
60 seconds:

- CPU load per core, and per task (core, priority, free stack)
- Heap: internal SRAM and PSRAM free, largest block, minimum free
- Stack usage of the tasks passed to `setTaskHandles()`, with a warning above 80%
- Command, parser and dispatcher counters
- Radio error responses (`?;`, `E;`, `O;`): totals, bursts, recent rate, last command before an error

When it is off, `start()` logs one line and returns without creating the task.

## Usage

```cpp
Diagnostics diagnostics(radioManager);
diagnostics.start();
diagnostics.setTaskHandles(usbTask, usb2Task, radioTask, displayTask, mainTask);

Diagnostics::scanI2CBus(i2cBusHandle);
Diagnostics::scanTCA9548Channels(i2cBusHandle, tca9548Handler);
```

`setTaskHandles()` stack sizes must match the `xTaskCreate()` calls in `main.cpp`.
`runButtonTestMode()` never returns; it logs every key code from both TCA8418 keypads.
The I2C scans and the button test mode do not depend on the Kconfig option.
