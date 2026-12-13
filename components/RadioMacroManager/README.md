# RadioMacroManager

Unified macro execution engine for all macro types - both semantic (hardcoded) and user-defined (stored).

## Overview

RadioMacroManager provides a single execution engine for:

1. **Semantic Macros**: Complex, stateful operations with conditional logic
   - Transverter mode (EX056, antenna, DRV out configuration)
   - Split operation (VFO copy, FR/FT commands)
   - Band change (planned)
   - Contest mode (planned)

2. **User-Defined Macros**: Stored CAT command sequences
   - Up to 50 macros stored in NVS via MacroStorage
   - F-button slot assignments (F1-F6 short/long press = 12 slots)
   - Pipe-separated commands executed with proper delays

## API

### Semantic Macros

```cpp
RadioMacroManager macros(radioManager);

// Enable transverter mode
macros.executeTransverterMacro(true);

// Enable split with VFO A copied to B
macros.executeSplitMacro(true, true);
```

### User-Defined Macros

```cpp
// Queue the macro assigned to an F-button slot (0-11) on the macro worker
esp_err_t result = macros.executeSlotAsync(0);  // F1 short press
```

`executeSlotAsync()` is the only entry point for user macros (F-keys and CAT
`MXE`). Runs execute one at a time on the `macro_async` worker task, off the
dispatch lock, so command streams never interleave and callers never block.
An `MXE` inside a macro is rejected (returns `ESP_ERR_INVALID_STATE`), so a
macro cannot re-queue itself or form a cycle.

The worker task and queue use static buffers owned by the object. In
`main.cpp` the object is a file-scope global, so they are created during
static initialisation and the worker starts with the scheduler.

## Features

- Commands dispatched through CATHandler for proper state tracking
- Configurable inter-command delay (50ms for user macros, 20ms for semantic);
  every pause is at least one tick
- State validation before execution
- Semantic macro error reporting via `getLastError()`

## Command Format

User macros store commands with `|` separator:
```
FA00014074000|MD2|DA1
```

At execution, each segment is dispatched with `;` terminator and 50ms inter-command delay.

## Dependencies

- RadioCore (RadioManager, CATHandler)
- MacroStorage (NVS persistence for user macros)
