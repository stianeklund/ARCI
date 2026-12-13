# ARCI Codebase Audit — 2026-12-13

Baseline: `main` @ `6e34389`. Progress against these findings is tracked in
[audit-2026-12-13-progress.md](audit-2026-12-13-progress.md); this file is the
frozen record of what was found.

## Method

Five independent reviewers each took one subsystem (RadioCore, transports, CAT
parser/handlers/state, input/I2C, lifecycle/build/tests) with the brief:
memory safety, concurrency, ESP-IDF/C++ practice, performance, robustness,
architecture. Each was told to skip findings already fixed in
[codebase-audit-claude-2026-07-13.md](codebase-audit-claude-2026-07-13.md)
unless the fix is incomplete or regressed. The main loop then re-read the code
for the items marked ✔.

Verdicts: **✔** re-verified by the main loop · **C** confirmed by the
reviewer's code trace · **P** plausible (mechanism confirmed, trigger depends
on timing/hardware).

The July audit's fixes (C1–M16) have held. New risk concentrates in the TX
queue added since July, the CAT parser's command-shape heuristics, and TCP
socket ownership.

## High

### R1. RX can overtake a queued TX and leave the radio transmitting ✔
`TransmitterCommandHandler.cpp:231` enqueues `TX;` at the back of the radio-TX
queue; `handleRX` (`:344`) sends `RX;` through `sendUrgentRadioCommand`
(`RadioManager.cpp:1304`), which uses `xQueueSendToFront`. With `TX;` still
queued behind other frames (boot sync, polling, auto-queries), the wire order
becomes `RX;` … `TX;`. TX ownership is already released, so the 30 s TX
watchdog only fires if the radio reports TX back.
Fix: RX acts as a barrier that drops queued `TX*` frames enqueued before it.

### T1. TCP bridge task exits permanently when another task closes a client socket ✔
`closeClientLocked()` runs on the routing task (`radio_task`) at
`TcpCatBridge.cpp:478/506/528`. The bridge task is usually blocked in
`select()` with that fd in its set; lwIP wakes `select()` and returns `-1/EBADF`
for a closed fd. The loop at `:646` treats every non-`EINTR` error as fatal →
`cleanup()` → task deletes itself. Triggers: WiFi blip, client that stops
reading (send buffer + 512 B pending TX overflow). Network CAT is dead until
reboot. Related (P): `recv()` outside the lock may read a reused fd number.
Fix: only the bridge task ever calls `close()`; other tasks set a close-request
flag and `shutdown()`. On `EBADF`, rebuild the fd set and continue.

### P1. Parser command-shape heuristics send wrong commands to the radio
Root cause: "has params ⇒ Set" and "all digits ⇒ int" instead of the spec.
- **P1a ✔** `SQ0;` (spec read form `SQP1;`) is classified Set; handler sends
  `SQ0000;` → squelch fully open. `SQ;` answered with hard-coded `SQ0050`.
  (`CatParser.cpp:209`, `ToneSquelchCommandHandler.cpp:274`)
- **P1b ✔** CW stop built as `KY 0;` (spec `KYP1;`, P1=`0`). CW text read from
  `ParamValue` (15-char inline cap), so `KY CQ CQ DE LA1ABC…` is truncated; a
  unit test (`test_cat_parser_frame.cpp:261-280`) asserts the truncation.
  (`CwCommandHandler.cpp:169-182`)
- **P1c ✔** `VG` reads param index 2 (VG has one param) → always sends `VG5;`;
  answers re-formatted unpadded. (`GainLevelCommandHandler.cpp:480,500`)
- **P1d C** `MR` reads answered locally with a fabricated all-zero record,
  channel zero-padded (spec space-padded `" 05"`), and overwrite
  `state.memoryChannel` (feeds IF P6/P7). A read→edit→MW memory programmer
  would erase real channels. (`MemoryCommandHandler.cpp:190-234, 371-430`)
- **P1e C** Default param branch turns `"010"` into int 10
  (`CatParser.cpp:353-359`). Radio answer `AC010;` fails the 3-digit check and
  stale state is forwarded; client `AC010;/AC011;` rejected. `SU0000000000000;`
  is forwarded as `SU0;` (a write becomes a read).
  (`AntennaCommandHandler.cpp:188-229`, `ScanCommandHandler.cpp:93-95`)
- **P1f C** `UR`/`UT` 36-digit payload is stored as a 15-char-truncated string,
  so the `!= 36` length check always fails; built-in default reply is 72 digits.
  (`AudioEqualizerCommandHandler.cpp:100-189`)
- **P1g C** `EQ00;` (read) treated as Set: writes `rxEqualizer` and marks cache
  fresh; replies emitted as `EQ<n>;` instead of `EQP1P2P3;`.
  (`AudioEqualizerCommandHandler.cpp:37-82`)

### L1. Build not reproducible from a clean clone; app partition 98.9 % full ✔
`sdkconfig` is gitignored; `sdkconfig.defaults` sets neither partition table,
flash size nor optimisation. Local `sdkconfig`: 2 MB flash,
`PARTITION_TABLE_SINGLE_APP_LARGE` (factory 1,536,000 B) vs `build/ARCI.bin`
1,518,640 B (~17 KB headroom). The committed `partitions.csv` (factory
0x1F0000) is never used. A fresh clone builds with IDF defaults (1 MB slot,
`-Og`) and will not fit. Dead AntennaSwitch (`istringstream`/locale) is a large
share of the image.

### D1. Macro execution: concurrent runs, heap race, self-recursion, bad slot parse
- **D1a ✔** F-keys call `executeSlot()` synchronously on ButtonTask
  (`ButtonHandler.cpp:1066-1132`), while CAT `MXE` runs the same code on
  `macro_async`. Streams interleave; both write unlocked `std::string
  lastStatus_` (`RadioMacroManager.cpp:51,442`) → heap corruption possible.
  ButtonTask also blocks N×50 ms + up to 2 s per dispatch (feeds I1).
- **D1b C** A macro containing `MXE<own slot>` re-queues itself forever; a
  single-command loop has no delay → `macro_async` (prio 5) spins → WDT reboot.
  (`MXCommandHandler.cpp:300`, `RadioMacroManager.cpp:43-58,312-330`)
- **D1c ✔** `MXE;` computes `';' - '0'` = 11 and runs slot 11; any non-digit
  maps to an arbitrary slot. (`MXCommandHandler.cpp:265-279`)

### I1. Button releases dropped while panel locked / interface off; MOX latch desync
- **I1a C/P** Interface-off and panel-lock checks discard events before
  `updateState()` (`ButtonHandler.cpp:1196-1228`, polling path `:2390`). Hold
  MOX → tune `TX2` → display sends `LK` → release: `RX;` never sent; carrier
  keyed until the 30 s watchdog; next physical press swallowed.
- **I1b C** MOX latch is a function-local `static bool isTx0On`
  (`ButtonHandler.cpp:2384`), never synced with `state.isTx`: after a watchdog
  or CAT `RX;` the next MOX press sends `RX;` (no-op); after CAT TX, MOX sends
  `TX0;` and the radio stays keyed.
- **I1c P** Long/short press decided against processing time, release timestamp
  unused (`Button.cpp:33-40`, `ButtonHandler.cpp:1186`). Main-loop note: the
  tap→long conversion requires a press processed alone long after its
  timestamp; with the current drain order this needs further confirmation.

## Medium

### R2. FA/FB coalescer reorders sets relative to later frames C
The newest FA/FB is emitted at the oldest unsent set's queue position, and the
drainer reads the slot after its pacing sleep (`RadioManager.cpp:1214-1216,
1356-1365`). `FA<X>;VV;FA<Y>;` reaches the radio as `FA<Y>;VV;` (VFO B = Y).
Same with BU/BD/UP/DN or TX between two FA sets. Fix: close the open slot when
any non-coalesced frame is enqueued.

### R3. Local PS1 silently suppressed by the power-off gate C
`updatePowerState(true)` runs for every source, but only CAT-client/panel
sources clear `powerOffRequestTime`; a macro/display `PS1;` is then dropped by
the gate while reporting success. (`InterfaceSystemCommandHandler.cpp:388-410`,
`RadioManager.cpp:1148`)

### R4. Radio writes that bypass pacing queue and power-off gate C
`txTimeoutTask` `IF;` (`RadioManager.cpp:2683`), keepalive `PS1;` (`:2742`,
currently disabled), 15-min EX refresh (`main.cpp:890`), final `PS;`
(`main.cpp:1205`). Can land within the 8 ms min gap (radio answers `?;`) and
skip wire-time error attribution.

### R5. NVS flash commits under `dispatchMutex_` C
AC answer changing per-band tuner policy → `saveTunerBandSettings` →
`nvs_commit` inline on `radio_task` (`RadioManager.cpp:1739-1742,1795` via
`AntennaCommandHandler.cpp:57,90`); MX writes (`MXCommandHandler.cpp:109,329`,
TODO-marked). Same class as July M6.

### R6. Panel read-compute-dispatch outside the dispatch lock (H4/M3 incomplete) C
`adjustUIValue` PL (`RadioManager.cpp:2962,2969`), `setHighCut/setLowCut/
setFilterWidth` (`:2316,2346`), notch and mode buttons (`ButtonHandler.cpp:
1570-1651, 2278-2376`). `UIState` is 8 independent atomics mutated from button,
display and encoder tasks → one detent can mix old value with new control.

### R7. Internal actions dispatched as source `UsbCdc0`; Panel errors sent to PC C
`sendLocal` uses `localHandler_` (source `UsbCdc0`) for FL1/FL2 auto-switch,
split FR/FT/VV etc. → errors and `?;` routed to CDC0, wrong lease priority.
`sendToSource(Panel)` maps to CDC0 (`CommandDispatcher.cpp:500-569`,
`RadioManager.cpp:528-531`).

### R8. Radio error attribution uses dispatch-time "last command" C
Dispatch-time recording (`CommandDispatcher.cpp:457-463,511-517`) includes
cache-answered queries; with the async drainer the wire order differs, so
`?;` is misattributed (e.g. to a CDC0 `FA;` answered from cache).

### R9. `UIDE0` (display comms disabled) only checked in `sendToDisplay` C
Bulk radio→display forwarding (`main.cpp:563`), SET mirroring
(`CommandDispatcher.cpp:479,533`), `refreshDisplayFrequencies`, `UIBL` writes
bypass the flag.

### T2. TCP bridges only started if WiFi connects within boot window C
`main.cpp:980-1072` — bridges created only inside `waitForConnection(15000)`;
nothing starts them on a later `GOT_IP` or restarts an exited bridge.

### T3. Network CAT surface: open by default; unauthenticated slots never expire C
Default token empty, bind 0.0.0.0 (`TcpCatBridge/Kconfig:93`,
`TcpCatBridge.cpp:201-245`). With auth on: no handshake deadline, no
`SO_KEEPALIVE`; two idle unauthenticated connections hold both slots.

### T4. UART overflow splices frames C/P
`UART_FIFO_OVF`/`UART_BUFFER_FULL` handlers flush the driver but leave
`m_accum` and the discard flag untouched (`SerialHandler.cpp:719-728`);
`FA000140` + `71000;` → a frequency never sent. Reachable because
`CONFIG_UART_ISR_IN_IRAM` is off and the driver is installed with intr flags 0.

### T5. UART frame callback assigned while UART tasks already run C
`setupUart()` (`main.cpp:327`) starts `uart_event_task` seconds before
`setOnFrameCallback` (`:1117`); plain `std::function` written/read across cores
(UB); frames queued earlier never wake their consumer.

### T6. USB CDC: non-CAT banner, stale replay, remote wakeup C/P
`"USB CDC Interface Ready"` (no `;`) written to CAT port at boot
(`main.cpp:1153`); lenient no-DTR mode buffers ~1.2 KB of AI frames replayed on
port open (`UsbCdc.cpp:69,376-380,436-438`); `tud_remote_wakeup()` on every
write while suspended (`:353-356,383-388`).

### T7. CDC backpressure: spurious drops, silent partial enqueue P
`availableForWrite()` try-locks and under contention counts only the 256 B
TinyUSB FIFO → drop → 200 ms…3.2 s throttle; `txEnqueue` can truncate while
`writeData` returns `ESP_OK` (`CdcSerialHandler.cpp:67-82`,
`UsbCdc.cpp:779-856`).

### P2. CAT handler correctness (spec mismatches) C
- FA/FB forwarded unvalidated (no 11-digit / full-parse check), cache marked
  fresh before radio confirms; range 2 GHz vs `isValidFrequency` 450 MHz
  (`FrequencyVfoCommandHandler.cpp:250-295,578,1877-1901`).
- RU/RD treated as absolute offset (spec: step), partial `from_chars`, junk
  forwarded (`:1279-1311,1357-1397`).
- DA set only forwarded if local state changed (`ModeCommandHandler.cpp:197-203`).
- SP query returns stale `splitSetting`; SP answers drive `splitEnabled`
  (`FrequencyVfoCommandHandler.cpp:916-971`).

### D2. MacroStorage init failure → boot loop C/P
`ESP_ERROR_CHECK(RadioManager::init())` (`main.cpp:325`) aborts on any
`MacroStorage::init` error (nvs_open, 4,863 B default blob `NOT_ENOUGH_SPACE`
in the 24 KB NVS).

### I2. Input decoding and event loss
- **I2a C** SimpleQuadratureEncoder stores rejected transitions' state (or skips
  it under lockout) → count drift/creep (`SimpleQuadratureEncoder.cpp:243-283`).
- **I2b P** PCF8575 encoders sampled only between blocking dispatch calls in the
  prio-12 task → lost / wrong-direction steps (`PCF8575Handler.cpp:299-361`,
  `MultiEncoderHandler.cpp:181-405`).
- **I2c C** TCA8418 stuck-INT recovery drains the FIFO and discards the events
  (`TCA8418Handler.cpp:862-879`).
- **I2d C** VFO encoder wake ISR on every edge of A and B (~5k ctx switches/s at
  5 rev/s) (`EncoderHandler.cpp:242-247,1112-1126`).

## Low

- **R10** `sendPowerOffToRadioAsync` ignores `xTaskCreate` result → PS0 lost
  silently (`RadioManager.cpp:1627`). C
- **R11** Fast off/on during boot task's final 500 ms skips boot sync
  (`RadioManager.cpp:1503-1544`). C
- **R12** Hot-path allocation: `RadioCommand::originalMessage` std::string per
  IF frame; string building under the dispatch lock; INFO log per encoder
  detent (`RadioManager.cpp:2921`). P
- **R13** Command hash mask `& 0x1F` (0–31, comment says 0–25); lowercase
  commands handled as uppercase but forwarded lowercase
  (`CommandDispatcher.h:311-316`). C
- **P3** Locally built IF/XI fields can be malformed (memory ch 0 → `022`;
  `appendNumber(-1)`; XI `'0'+(-1)`) (`StatusInfoCommandHandler.cpp:154,908-941`). C
- **P4** Fabricated/default replies (`FW500`, `SQ0050`, `VG005`, `SS000`, `QR`+
  zeros); TX-time local answers without `hasCachedValue`; `formatResponse4D`
  prints `'/'` for negatives (`BaseCommandHandler.cpp:456-463`). C
- **P5** Range mismatches vs spec: MG 0–255 (spec 0–100), ML 0–255 (0–20), PC
  accepts 0 (min 5), PS rejects 9, TC set unvalidated (`TC -1;`). C
- **P6** Command-cache hash clusters (16 base classes; 20 keys overflow the
  8-probe window); `record()` claims slots without CAS (`RadioState.h:66-121`). C
- **P7** IS handler: 2× `ESP_LOGI` + `ostringstream` per frame
  (`ReceiverProcessingCommandHandler.cpp:192-220`). C
- **T8** WiFiManager: `ESP_ERROR_CHECK` on recoverable init failures; connected
  bit never cleared; no `WIFI_PS_NONE` (`WiFiManager.cpp:38-147,359`). C
- **T9** TCP `stop()` join timeout then destructor frees `this` while the task
  runs (latent; bridges never destroyed) (`TcpCatBridge.cpp:108-112`). C
- **T10** AntennaWebSocketClient bugs (int vs `ESP_OK` compare → double step,
  unlocked shared state, reconnect UAF) — latent, component unreachable. C
- **I3** `modeNames[currentMode]` with `-1` before first MD answer
  (`ButtonHandler.cpp:2327,2378`) — UB. C
- **I4** Multi-knob switch press level-polled at 10 ms; lost while task blocked
  (`SimpleQuadratureEncoder.cpp:376-386`). P
- **I5** TCA8418 INT any-edge → extra empty drain per event; mux channel
  rewritten every transaction (`TCA8418Handler.cpp:153`,
  `TCA9548Handler.cpp:166-175`). C
- **I6** TCA8418 health check every 5 min, comment says 30 s
  (`TCA8418Handler.cpp:412,466-479`). C
- **I7** `pressed` means released throughout the TCA8418 key path (correct net
  behaviour, misleading names/comments). C
- **I8** PCNT read-then-clear loses edges in between (`EncoderHandler.cpp:420-424`). C
- **L2** `xTaskCreate` results ignored in ButtonHandler:88, EncoderHandler:274,
  ADCHandler:42, RadioMacroManager:21 (M16 incomplete). C
- **L3** `pdMS_TO_TICKS(5)` = 0 at 100 Hz (`RadioMacroManager.cpp:192`,
  `TCA8418Handler.cpp:266,283,289`). C
- **L4** NvsManager: handle leak on `loadRadioState` error paths; write-only
  keys; dead sync branch (`NvsManager.cpp:89-218`). C
- **L5** Macro blob unversioned; size mismatch loads defaults in RAM only and the
  next write silently replaces the user's macros (`MacroStorage.cpp:56-60`). C
- **L6** Diagnostics CPU% divides by core count (wrong for IDF v6); all output
  DEBUG and compiled out; deep-stack tasks unmonitored. C
- **L7** Dependencies unpinned (`led_strip: '*'`, `espressif/usb: '*'`),
  `dependencies.lock` gitignored. C
- **L8** WDT fed once per 32-frame batch; two slow dispatches can exceed 5 s
  (`main.cpp:503,608`). P
- **L9** `CONFIG_ESP_COREDUMP_ENABLE_TO_NONE` with WDT panic on → field crashes
  leave no data. C
- **L10** lwIP `tcpip` task prio 18, no affinity — contradicts "core 1 isolated"
  comment (`main.cpp:1179-1188`). C
- **L11** Global `-Wno-format` (root `CMakeLists.txt:17`). C
- **L12** Boot I2C scans (~1,050 probes) for compiled-out DEBUG output; stuck
  SDA → ~100 s boot stall (`main.cpp:243,257`). P
- **L13** Test/dead code in production: RadioCore `PRIV_REQUIRES unit_test`
  (cycle), `main` requires unity, `MockSerialHandler.cpp` in SerialHandler lib,
  Audio component unused, `radio_constants.*` unused. C
- **L14** Tests: 12 `TEST_ASSERT_TRUE(true)` + 16 `TEST_IGNORE` remain; no tests
  for MacroStorage, MX parsing, NvsManager; singletons leak state between
  tests; unit builds bypass the TX queue. C
- **X1** Dead code: AntennaSwitch (~1.7k LOC, public dep of RadioCore), orphan
  RadioManager/ButtonHandler/EncoderHandler/RadioMacroManager/ParserUtils
  methods (lists in reviewer reports). C

## Architecture

1. **Spec-driven command table** generated from `ts590sg_cat_commands_v3.json`
   (read form, field widths, string vs int); re-serialise every Set from
   validated fields instead of forwarding `originalMessage` (~17 sites).
2. **TX scheduler unit** extracted from RadioManager (queue, drainer, coalescer,
   pacing, gate, urgent path) as the sole owner of the radio UART.
3. **Single socket owner per TCP bridge**; other tasks queue TX + signal.
4. **Shared `CatFrameAssembler`** for UART/CDC/TCP with one resync rule.
5. **Split god files**: RadioManager.cpp (3.1k) → TX scheduler, panel UI
   controller, power session, TX safety monitor, origin router;
   ButtonHandler.cpp (2.6k) → key table, F-key table, BandController,
   ModeCycler.
6. **Dependency cycles** RadioCore↔{RadioMacroManager, CommandHandlers,
   NvsManager, unit_test}; singletons (MacroStorage, DisplayLatencyProfiler,
   ExtendedMenuState, static UsbCdc) against the no-globals rule.

## Holding up well

No lock-order cycles; no sleeps under `dispatchMutex_`; `dispatchToggle` /
`dispatchCycleLocked` correct; mux `ChannelGuard` atomic; `getMessageView`
copy-out; ISRs FromISR-only; PCNT x4 decoding correct; `rtos_mutex.h` RAII;
`-fno-exceptions/-fno-rtti`, stack canary, brownout on.
