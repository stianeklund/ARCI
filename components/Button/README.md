# Button

Press/hold state machine for one key, driven by timestamped edges. It has no
GPIO or timer code; `MatrixButton` (ButtonHandler) feeds it TCA8418 key events.

## API

```cpp
explicit Button(uint32_t longPressTime = 1000);

void update(int64_t nowMs);            // Declares a long press for a key still held at nowMs
void handlePress(int64_t pressMs);     // Key went down at pressMs
void handleRelease(int64_t releaseMs); // Key went up at releaseMs

bool isPressed() const;
bool hasStateChanged() const;

bool wasLongPressed();    // Once, when the hold first reaches the long-press time
bool wasShortPressed();   // Once, on release of a short press
bool wasShortReleased();  // Same event as wasShortPressed()
bool wasLongReleased();   // Once, on release of a long press

void discardEvents();     // Drop pending one-shot events (input gated)
```

## Behaviour

- Long vs short is decided from event timestamps only, never from when the
  owner processes an event, so a queued event drained late is classified
  correctly.
  - On release: long when `releaseMs - pressMs >= longPressTime`.
  - While held: `update(nowMs)` declares long once
    `nowMs - pressMs >= longPressTime`. Pass a `nowMs` taken after every
    earlier edge has been applied.
- The `was*()` accessors are one-shot: each reports its event once per press.
  A long press first detected at release reports both `wasLongPressed()` and
  `wasLongReleased()`.
- No debouncing: TCA8418 matrix keys are debounced in hardware.

## Dependencies

None.
