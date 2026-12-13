# RadioCore

Central radio management system providing CAT command processing, state management, and multi-client routing.

## Overview

RadioCore contains the core radio control logic:

- **RadioManager** - Central coordinator for state, command dispatch, and serial I/O
- **RadioTxScheduler** - The only writer of the radio UART (owned by RadioManager)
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