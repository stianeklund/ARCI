# RadioCore

Central radio management system providing CAT command processing, state management, and multi-client routing.

## Overview

RadioCore contains the core radio control logic:

- **RadioManager** - Central coordinator for state, command dispatch, and serial I/O
- **RadioTxScheduler** - The only writer of the radio UART (owned by RadioManager)
- **PowerSession** - Boot sync after power-on, transverter menu sync, paced power-off
- **BandTunerPolicy** - Current band and the per-band ATU IN/THRU policy
- **TxSafetyMonitor** - TX timeout recovery, stuck-tuning backstop, IF polling while transmitting
- **QueryOriginRouter** - Routes a radio answer to the interface that sent the query
- **DisplaySink** - The one path to the display UART; honours UIDE0
- **PanelUiController** - Value popups (UIState) and panel gain/filter/IF-shift adjustments
- **CATHandler** - Parses CAT frames and routes to CommandDispatcher
- **CommandDispatcher** - Routes commands to appropriate handlers based on prefix
- **ForwardingPolicy** - Determines which responses to forward to which interfaces

## Architecture

```
USB CDC ────┐
            │
TCP/IP  ────┐
            ├─► CATHandler(local) ──► CommandDispatcher ──► CommandHandlers
Radio(RRC) ─┤                              │                      │
            ├─► CATHandler(remote)         │                      │
Display ────┘                              ▼                      ▼
                                    RadioState ◄────── State Updates
```
RRC in this case is the RemoteRig but it could very well be the real deal. 

## Radio TX path

Every frame to the radio goes through `RadioTxScheduler`. `RadioManager` owns it by
value and forwards to it (`sendRadioCommand`, `sendBackgroundRadioCommand`,
`sendUrgentRadioCommand`); command handlers reach it through `PacedRadioChannel`.

- **Paced queue + drainer.** `send()` validates, applies the power-off gate and
  enqueues without blocking (a full queue drops and counts). One drainer task writes
  the UART with at least 8 ms between write starts (one frame per 10 ms tick).
- **FA/FB coalescing.** At most one queued absolute set per VFO (`RadioTxCoalescer`).
- **Background producers** (boot sync, transverter menu sync) wait until more than
  `INTERACTIVE_RESERVE` slots are free.
- **Urgent RX.** `sendUrgent()` jumps the queue; an RX cancels every TX queued before
  it (`RadioTxBarrier`); on a full queue it writes directly.
- **Power-off gate.** After a user PS0 only `PS0;` and `RX` frames pass.
- **No queue** (unit-test builds, or queue creation failed): frames are written inline.

Locks, in order: dispatch (RadioManager) -> wire -> enqueue. The drainer takes wire,
then enqueue for the coalescer take and barrier check, releases enqueue and writes the
UART while it still holds wire. Every direct write takes wire with enqueue released.

**Error attribution.** Each UART write records the frame and its time
(`LastRadioWrite`, read via `RadioManager::lastRadioWrite()`). `CommandDispatcher`
attributes the radio's `?;`/`E;`/`O;` to that frame and routes the reply to the CAT
client that requested its prefix (pending-request ring), so a query answered from the
cache cannot take the blame.

## RadioManager collaborators

`RadioManager` owns each collaborator by value and keeps its public methods as
one-line forwarders, so handlers and other components still take `RadioManager&`.
Pure decision logic is in small lock-free classes that unit tests call directly.

- **PowerSession.** `requestBootSync()` starts the `boot_seq` task while powered on;
  `BootSyncGate` keeps it to one task and turns a request during a sync into one more
  run. The sync runs the transverter menu sync and the ATU apply first, then queries
  core state, common menus and all EX menus through `sendBackground`, then saves the EX
  menu to NVS. `sendPowerOffAsync()` sends PS0; three times, 50 ms apart, from a
  one-shot task (inline when the task cannot be created).
  **R14.** A local PS1 sets `powerOn` before the radio is up, so the radio's PS1 answer
  is no state change. `LocalPowerOnLatch` remembers a local PS1 that turned the
  interface on; the radio's next PS1 answer runs the boot sync, as for a power-on first
  noticed from the radio. A local PS0 clears the latch; a PS1 to an interface that is
  already on does not arm it.
- **BandTunerPolicy.** Band from VFO A (`bandFromFrequency`, constexpr). The ATU policy
  is two masks in `RadioState`; `applyCurrentBandTunerSetting()` sends `AC010;`/`AC000;`
  on a receive-band change and at boot sync (not while powered off).
  **R5.** An AC set or answer that changes the policy runs on the dispatch path (often
  radio_task). It only calls `NvsManager::requestTunerBandSave()` (a notification bit);
  the `nvs_save` worker reads the latest masks and commits. Requests made before the
  worker runs fold into one commit.
- **TxSafetyMonitor.** `tx_timeout` (1 s): a TX that ARCI commanded is ended with RX;
  when it reaches its time limit, repeated until the radio reports RX. The limit is 30 s;
  for SEND and DATA SEND the display may set 30 to 600 s (`UITLnnn;`, kept in RAM only),
  TX Tune stays at 30 s. A new value also counts for a TX that is on, from its start. A TX
  keyed at the radio (MIC PTT, a Remoterig) has no limit while the radio reports it. Any TX
  ends 30 s after the last report of it, and a commanded one that comes back after a lost
  RX; gets 30 s. If the radio does not answer, TX is force-released
  and RX sent through the panel handler, with a direct urgent RX as fallback; clears a
  stale `isTuning`; polls `IF;` every 500 ms while transmitting. Optional `keepalive`
  (`CONFIG_RADIOCORE_MANUAL_KEEPALIVE`): PS1; every 5 s while on and not transmitting.
- **QueryOriginRouter.** One slot per 2-char prefix with the source, exact prefix
  and a pending count; a burst of same-prefix queries from one source gets one answer
  each. RadioManager sends the matched answer (`routeMatchedAnswerWithSource`).
- **DisplaySink.** An `ISerialChannel` in front of the display UART. Every display write
  uses it: `sendToDisplay`, `sendToSource(Display)`, and the display `CATHandler`, which
  replies through `displayChannel()`. **R9.** While `UIDE0` is in force every frame is
  dropped; only the UIDE answer (`sendDisplayCommsReply`) and the SHIFT/WIDTH knob
  (`sendDisplayKnob`) pass. A frame that does not
  arrive rolls back its display dedup slot. Also the UIPS wake/query policy
  (`signalUserActivity`).
- **PanelUiController.** Owns `UIState`: `enter`/`exit`/`adjust`/`checkTimeout`, plus
  AF/RF gain, FW, IS, SH and SL from the panel. **R6.** Each method holds
  `lockDispatch()` (the recursive dispatch lock) across its reads and dispatches, so a
  detent cannot mix one popup's value with another's range and a CAT set cannot land
  between read and dispatch. ButtonHandler and MultiEncoderHandler hold the same lock
  around a whole key handler or detent. **R15.** `ToggleTarget::Transmit` decides the
  MOX short press (`transmitToggleFrame`) under the lock.

## Key Features

- **Multi-source routing** - USB CDC0, CDC1, TCP, Display, Panel, Radio, Macro
- **Query-answer pairing** - Routes radio responses to originating interface
- **TTL caching** - Serves cached responses for recent queries
- **TX ownership** - Mutual exclusion with timeout protection
- **Control lease** - Priority-based arbitration for multi-client scenarios

## Configuration

Kconfig options for:
- Polling intervals (normal/burst modes)
- AI mode behavior
- Transverter offset settings

## Dependencies

- StateManager (RadioState)
- CatParser
- CommandHandlers
- ISerialChannel
- CommonConstants