# ButtonHandler

Handles button inputs and interfaces with RadioManager for radio control operations.

## Overview

All front-panel keys are on two TCA8418 key matrices: TCA #1 carries the left
and right panel keys, TCA #2 carries F1-F6. There are no GPIO buttons.

- The TCA8418 keypad callbacks only enqueue key events. `buttonTask` drains the
  queue and owns every `MatrixButton`, so button state is never shared between
  tasks.
- Every key is one row of a `constexpr` table in `ButtonHandler.cpp`:
  - `kPanelKeys` (TCA #1): `{key, &ButtonHandler::handleX, Trigger, Gate, Scope}`.
    `Trigger` says when the handler runs: `LongWhileHeld` (also polled while
    held, so a long press acts at 500 ms), `LongAtRelease`, `KeyUp` or
    `KeyDown`. `Gate` says what blocks it: `Panel` (`isPanelInputAllowed()`),
    `Mox` (MOX gates itself so it can always end a panel TX) or `None` (POWER).
    `Scope` says whether the handler runs inside the dispatch lock: `Dispatch`
    (`RadioManager::lockDispatch()` spans the handler, so its reads of the popup,
    mode, notch or TX state and its dispatches are one critical section, R6) or
    `Unlocked` (XVTR: its macro waits for radio answers, which `radio_task` can only
    process while the lock is free). The edge path and the held-key poll both read
    the row, so they cannot disagree. `static_assert`s reject duplicate key codes and
    key codes that share a handler but not its trigger, gate and scope.
  - `kFunctionKeys` (TCA #2): `{key, shortSlot, longSlot}`. F1-F6 short/long
    presses run user macro slots 0-11 via
    `RadioMacroManager::executeSlotAsync()`.
- Adding a key is one table row (and `kPanelKeyCount` in the header).
- `PanelCycling.h` holds the pure band and mode stepping rules (`nextBand`,
  `hasBandSlots`, `nextCycleMode`, `alternateMode`), tested directly.

## API

```cpp
ButtonHandler(radio::RadioManager* radioManager, radio::RadioMacroManager* macroManager);

void setupTCA8418KeyMappings(TCA8418Handler* tca8418);       // TCA #1 callbacks from kPanelKeys
void setupF1F6KeyMappings(TCA8418Handler* tca8418Handler2);  // TCA #2 callbacks from kFunctionKeys
void start();  // start buttonTask
void stop();
```

`main.cpp` calls both setup methods and then `start()`.

## Notes

- Uses `MatrixButton` (a `Button` fed by TCA8418 events) for short/long-press detection; keys are debounced by the TCA8418 hardware
- Actions performed via RadioManager helpers and RadioMacroManager
- **Band stacking memory belongs to the radio.** A normal BND+ or BND- press selects the target radio band memory, then sends `MD;` only to read its selected mode. ARCI neither persists a per-band mode preference nor sends an `MDx;` setting that could overwrite the selected radio slot. Long press cycles the current band's radio slots.
- **MOX short press is a locked toggle (R15).** It calls `dispatchToggle(panel, ToggleTarget::Transmit, permission)`: `RX;` while transmitting, else `TX0;`, with the TX state and owner read under the dispatch lock. A locked panel (or interface off) passes `TogglePermission::EndOwnOnly` and can only end a TX the panel started. The tune long press (`TX2;` while held, `RX;` on release) is unchanged.
- **Display writes go through the display sink.** The POWER short press sends `UIBL255;`/`UIBL000;` via `RadioManager::sendToDisplay`, so `UIDE0` blocks it (R9).
- **Boolean toggles are atomic.** Buttons that flip an on/off radio setting (RF attenuator, preamp, RIT, XIT, VOX, TX-ATU) call `RadioManager::dispatchToggle(handler, ToggleTarget)` rather than reading state and inverting locally. `dispatchToggle` resolves the read+invert+dispatch as a single critical section under the dispatch lock, so a concurrent CAT client (or radio answer) cannot make the press a no-op or flip the wrong way.
- **PROC is a three-state atomic cycle.** A normal PROC press selects `OFF → PROC → DATA → OFF` through `RadioManager::cycleProcessorDataMode`; every transition disables the active mode before enabling the other, so PROC and DATA cannot coexist. A long press retains the processor-level popup, which now contains only input and output levels.
- **Other multi-state cycles are atomic too.** Buttons that step through several states — noise reduction (`NR`) and noise blanker (`NB`), including the NB popup-open active cycle — call `RadioManager::dispatchCycleLocked(handler, CycleTarget)`, the cycle analogue of `dispatchToggle` (read current → advance → dispatch, under the lock). Long-press/absolute actions (e.g. `AC111;` start-tuning) keep their own logic here.
