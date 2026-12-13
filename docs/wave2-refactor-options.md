# Wave 2 Refactors — Option A/B

The options weighed for the structural half of the 2026-12-13 remediation
(the audit's Architecture items 1–6, in
[codebase-audit-2026-12-13.md](codebase-audit-2026-12-13.md)), and why each
was chosen. Per-commit status and open items are in
[audit-2026-12-13-progress.md](audit-2026-12-13-progress.md).

Sizes, file names and line counts below describe the tree after wave 1
(`c29407d`), before any of this work. Architecture item 3 (single socket
owner per TCP bridge) was done in wave 1 (`c9a3a0c`).

## Decisions (2026-12-13)

| Item | Choice | Commits |
|---|---|---|
| 1 RadioManager | A — incremental extraction, facade kept | `dfb87f8`, `7b13f4c`, `5098c2e` |
| 2 Spec descriptors | A — offline generator, committed header, `--check` | `5fe52d7`, `6c186bf`, `a5318f0` |
| 3 ButtonHandler | A — table-driven bindings | `f8bce6b` |
| 4 Frame assembly | A — shared `CatFrameAssembler` | `b052c69` |
| 5 Cycles + globals | B — targeted | `8908e6c` |
| 6 AntennaSwitch | Delete | `f164f2c` |

Wave 2 started before wave 1 had been built or tested on target, so the
validation gate covers both waves.

## Summary

| # | Refactor | Option A (recommended) | Option B | Fixes |
|---|---|---|---|---|
| 1 | RadioManager decomposition | Extract collaborators one at a time; RadioManager stays the facade | Narrow interfaces (`IRadioTx`, `IDisplaySink`) replace `RadioManager&` everywhere | R6, R8, R9, R14, R15, R4 leftovers |
| 2 | Spec-driven CAT descriptors | Offline generator → committed header + freshness check | CMake generates the header at build time | P1 class, P8, P9, 20 raw-forward sites |
| 3 | ButtonHandler | Table-driven bindings inside one class | Split into feature classes | PROC key divergence, dead triggers |
| 4 | CAT frame assembly | One `CatFrameAssembler` for UART/CDC/TCP | Keep three framers, share one test suite | Framing divergence (T4 class) |
| 5 | Dependency cycles + globals | Full: one-way component graph, all singletons injected | Targeted: remove the singletons that leak between tests and the `void*` | L14 test leakage, review cost |
| 6 | AntennaSwitch (prerequisite) | Delete | Quarantine behind Kconfig, private dependency | Flash size, RadioCore public deps |

## 1. RadioManager decomposition

**Problem.** `RadioManager.cpp` is 3,193 lines and its header 1,193. Sixty
files outside RadioCore include it, and every command handler takes
`RadioManager&`. The open lock-discipline findings (R6, R9, R15) all live in
code that has no single owner.

Measured seams in `RadioManager.cpp`:

| Collaborator | Current code | Lines |
|---|---|---|
| `RadioTxScheduler` | `validateRadioCommand` … `radioTxDrainTask` (queue, drainer, coalescer, barrier, wire lock, pacing, gate) | ~375 |
| `PanelUiController` | `setAfGain` … `setLowCut`, `enterUIMode` … `checkUITimeout` | ~585 |
| `PowerSession` | `bootSequenceTask` … `sendPowerOffToRadioAsync` | ~205 |
| `BandTunerPolicy` | `updateBandFromVfoA` … `decodeBandFromFreq` | ~190 |
| `TxSafetyMonitor` | `txTimeoutTask`, `keepaliveTask` | ~170 |
| `DisplaySink` | `setDisplaySerial` … `setDisplayScreensaverTimeout`, plus 21 direct display writes elsewhere | ~135 + call sites |
| `QueryOriginRouter` | `noteQueryOrigin` … `routeMatchedAnswerWithSource` | ~110 |

Together that is about 1,800 lines, which would leave `RadioManager.cpp` at
about 1,400.

### Option A — incremental extraction behind the facade (recommended)

Each collaborator becomes a class in RadioCore that RadioManager owns by
value. RadioManager keeps its public methods and forwards to them, so the 60
dependents and every handler signature stay unchanged. One collaborator per
commit, in this order:

1. **`RadioTxScheduler`.** It becomes the only holder of the radio UART: the
   queue-bypassing writers (no-queue fallback, unit-test inline path) move
   inside it, and wire-time error attribution (R8) moves with the drainer.
   `PacedRadioChannel` keeps working unchanged. The pure units
   (`RadioTxCoalescer`, `RadioTxBarrier`) stay as they are.
2. **`PanelUiController` + `DisplaySink`.** One mutex owns the eight `UIState`
   atomics, and every read-compute-dispatch runs under the dispatch lock (R6).
   All 21 display writes go through `DisplaySink`, which is the one place that
   honours `UIDE0` (R9). Add `ToggleTarget::Transmit` so the MOX short press
   is decided under the lock (R15).
3. **`PowerSession`.** Absorbs the boot-sync gate and fixes R14 (local PS0→PS1
   never re-syncs) where the power state lives.
4. **`TxSafetyMonitor`**, **`QueryOriginRouter`**, **`BandTunerPolicy`.** These
   are mechanical moves. The tuner NVS save (R5 remainder) moves to the
   deferred NVS worker as part of the band policy step.

- **For:** each step is behaviour-preserving and reviewable on its own.
  Wave-1 tests keep passing without edits. Each collaborator gets pure,
  host-testable logic in the style of `RadioTxCoalescer`.
- **Against:** RadioManager stays the hub, so the RadioCore ↔
  CommandHandlers dependency cycle remains (see item 5).
- **Effort:** about 6 commits, each moving 200–600 lines.

### Option B — narrow interfaces replace `RadioManager&`

Handlers and input components depend on `IRadioTx&`, `RadioState&` and
`IDisplaySink&` instead of the whole manager. RadioManager becomes a
composition root that `main.cpp` wires up.

- **For:** breaks the cycles properly. Handler tests no longer need a full
  RadioManager with its tasks and queues.
- **Against:**
  - It touches about 60 files.
  - The handler signature `handleCommand(cmd, radioSerial, usbSerial,
    RadioManager&)` changes in 15+ handlers.
  - Every test fixture must be rebuilt.
  - Either one large change, or a long period with two APIs.
  - It reopens files that wave 1 just stabilised, before any hardware
    feedback on them.

**Recommendation: A.** The interfaces in B come out naturally from A:
`RadioTxScheduler`'s public API *is* `IRadioTx`. Handlers can move to it one
group at a time after A, if the cycle still hurts.

## 2. Spec-driven CAT command descriptors

**Problem.** Command shape is still mostly hand-coded:

- 20 sites forward `originalMessage` to the radio as typed.
- `CatReadForms.h` (94 lines) covers only parameterised reads.
- `setToReadMap` in `CommandDispatcher.cpp` is a separate hand-written map,
  kept in sync by `tools/validate_set_to_read_map.py`.
- Wave 1 found ranges and widths wrong in ~15 commands. P8 and P9 list more.

The spec has 107 commands and 247 parameters. Its quirks:

- 9 parameter types, including `alias`, `spaces` and `character`.
- One command has more than one set format (KY).
- One parameter has no width.

### Option A — offline generator, committed header (recommended)

`tools/gen_cat_spec.py` reads the JSON and writes
`components/CatParser/include/CatSpecTable.h`. That header is a `constexpr`
array of `{prefix, supports, read form, params[{width, type, min, max}]}`.
`--check` mode fails if the committed header is stale; this extends the
existing validator. Small helpers on top:

- `cat::spec::validate(frame, kind)`
- `cat::spec::formatSet(prefix, values…)`

The generated table then replaces `CatReadForms.h` and `setToReadMap`.
Handlers migrate in groups (VFO, gain, tone, …): each Set is validated and
re-serialised from the parsed fields instead of forwarding the raw frame.

- **For:**
  - No change to the build system.
  - The generated header shows up in diffs, so spec changes are reviewed as
    code.
  - The generator fails loudly on an unknown parameter type.
  - Migration can stop at any group.
- **Against:** someone has to run the generator after editing the JSON. The
  `--check` mode catches that, but only if it runs in CI or a pre-commit hook.

### Option B — generate at build time from CMake

An `add_custom_command` in CatParser runs the generator with IDF's Python on
every build.

- **For:** the table can never be stale.
- **Against:**
  - It adds a Python step to the IDF component build, which runs on the
    Windows side.
  - The generated code is invisible in review.
  - A generator bug shows up as a build failure rather than a diff.
  - Custom commands in IDF components are fiddly to get right with
    `idf_component_register`.

**Recommendation: A.** Migration order: reads and validation first (low
risk), then re-serialising Sets for the 20 raw-forward sites, one handler group
per commit, with a table-driven test that runs every spec command's example
through `validate`.

## 3. ButtonHandler

**Problem.** `ButtonHandler.cpp` is 2,605 lines with about 45 methods. Each
key is wired in several places:

- 31 `[this]` lambdas and 31 `emplace` calls.
- 38 `case MatrixKey::` labels across duplicated switches. They have
  already drifted: PROC 0x08 and its alternate 0x0E poll long-press
  differently.
- Uncalled `trigger*` functions and `setupDiagnosticMode` remain.

### Option A — table-driven bindings in one class (recommended)

- One `constexpr KeyBinding kKeys[] = {{key, &ButtonHandler::handleX,
  LongPress::Poll}, …}` replaces the lambdas, the `emplace` calls and both
  switches.
- One `kFunctionKeys[] = {{key, shortSlot, longSlot}}` replaces the F-key
  block.
- Delete the dead triggers.
- Mode cycling and band-slot stepping become free functions with tests.

Estimated size: 2,605 → about 1,600 lines in the same files.

- **For:** fixes the drift as a class, makes adding a key a one-line change,
  and has a small diff surface.
- **Against:** the class is still large.

### Option B — feature classes

`BandController`, `ModeCycler`, `MoxController` (tune state, lock rules),
`FilterPopupButtons`, `PowerButton`, with ButtonHandler as the event pump.

- **For:** each feature can be reasoned about and tested on its own.
- **Against:** more files and wiring, which the project rules warn against
  ("avoid needless abstraction"). Most handlers are 20–60 lines of stateless
  dispatch.

**Recommendation: A**, then pull out only the features that own state
(`MoxController`, and band-slot memory) if they keep growing.

## 4. CAT frame assembly

**Problem.** Three framers each split the byte stream on `;`, with different
buffers and overflow rules:

- UART: `m_accum[MAX_MESSAGE_LENGTH]`, plus the wave-1 resync after RX loss.
- CDC: a 512-byte accumulator plus a 256-byte frame buffer, discarding
  oversized frames.
- TCP: 128-byte frames, discarding oversized frames.

T4 and July's M8 were both bugs in this logic.

### Option A — one `CatFrameAssembler<N>` (recommended)

A header-only template:

- fixed buffer;
- `feed(bytes)` invokes a callback per complete frame;
- `markRxLoss()` replaces UART's `resyncAfterRxLoss`;
- one rule: an overflow or a gap discards through the next `;`.

Each transport keeps its size. Host-tested once with the byte sequences from
the wave-1 tests. About 150 lines added; roughly 250 removed across the three
transports.

- **For:** a single behaviour, tested once.
- **Against:** CDC's two-buffer layout needs to collapse into one, a small
  behaviour change that needs a USB check.

### Option B — keep three framers, share one test suite

A shared table of byte sequences and expected frames runs against all three.

- **For:** no transport code changes.
- **Against:** the divergence stays; the tests only detect it.

**Recommendation: A.** It is small and independent of the other refactors,
which makes it a good first refactor.

## 5. Dependency cycles and globals

**Problem.** The current graph, from CMake `REQUIRES`:

- RadioCore → CommandHandlers → RadioCore
- RadioCore → RadioMacroManager → RadioCore
- RadioCore → NvsManager → RadioCore (hidden behind `void *nvsManager_`)
- ButtonHandler → TCA8418Handler → ButtonHandler
- RadioCore publicly requires AntennaSwitch and TcpCatBridge.

Singletons: `MacroStorage`, `DisplayLatencyProfiler`, `ExtendedMenuState`,
`NvsManager::s_instance` and the all-static `UsbCdc`. Two of these
(`MacroStorage`, `ExtendedMenuState`) leak state between unit tests.

### Option A — one-way graph, everything injected

- `main.cpp` registers handlers into the dispatcher (no RadioCore →
  CommandHandlers edge).
- A typed `IRadioPersistence` replaces `void*`.
- TCP bridges reach RadioCore through a small `IClientSink`.
- TCA8418 delivers events through a callback type only.
- All singletons are owned in `main.cpp` and passed by reference.

- **For:** clean layering, matching the "direct wiring, no globals" rule.
- **Against:** it overlaps heavily with item 1 Option B, touching the same
  60 files. Doing it without 1-B leaves half-injected code.

### Option B — targeted (recommended with 1-A)

- Replace `void* nvsManager_` with a typed pointer to a narrow interface.
- Make `MacroStorage` and `ExtendedMenuState` owned instances, injected
  where used. This fixes test leakage (L14).
- Make AntennaSwitch a private dependency, or delete it (item 6).
- Leave the RadioCore ↔ CommandHandlers cycle, which is benign under IDF
  because the two are linked together.

**Recommendation: B now.** Revisit A only if item 1 later moves to narrow
interfaces.

## 6. AntennaSwitch

About 1,700 lines plus ~1,600 lines of docs. It is unreachable:
`getAntennaSwitch()` has no callers and `CONFIG_ANTENNA_SWITCH_ENABLED` is
off. Even so, RadioCore requires it publicly, which pulls the HTTP client,
websocket client and cJSON into every input component's include paths, and
its `istringstream` parsing adds measurable image size. The reviewers also
found latent bugs (T10).

- **Option A — delete.** Git history keeps it.
- **Option B — quarantine.** Private dependency, compiled only when the
  Kconfig option is on, fix T10 before anyone enables it.

**Recommendation: A**, unless the antenna switch is on your roadmap. The same
sweep deletes, without needing a decision:

- the Audio component and `radio_constants.*`;
- the unused CDC API and the orphan methods the reviewers listed;
- the dead per-component `test/CMakeLists.txt` files (L15).
