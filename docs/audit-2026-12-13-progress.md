# Audit 2026-12-13 — Remediation Status

- **Findings:** [codebase-audit-2026-12-13.md](codebase-audit-2026-12-13.md),
  frozen at baseline `6e34389`. Its file:line references point into that
  baseline, not into the current tree.
- **Design decisions** for the structural work:
  [wave2-refactor-options.md](wave2-refactor-options.md).
- **Remediation commits:** `bea6330` … `3706b39` on top of `6e34389`, listed
  below in order. Wave 1 fixes correctness and safety bugs; wave 2 is
  structural.

## Verification state

Every changed translation unit was syntax-checked from WSL with
`tools/syntax_check.py` (xtensa g++ `-fsyntax-only`). **Nothing has been
linked, built as a whole, unit-tested on target or run on hardware.** The
[validation gate](#validation-gate) lists what still has to run. A reviewer
should treat every behaviour claim below as intended, not observed.

Bisect caveats (intermediate commits that are knowingly inconsistent):

- `9aaf49d` makes panel RU/RD send relative steps; until `1d3bb8d` the RU/RD
  handler still treats them as absolute.
- `1d3bb8d` breaks the two ButtonHandler tests that seed split through SP;
  `3e5640f` updates them.
- `1d3bb8d`'s regression tests live in the shared consolidated handler test
  file and are committed in `b929814`.

## ID key

IDs come from the audit: **R** RadioCore, **T** transports and network,
**P** CAT parser and handlers, **D** macros, **I** panel input, **L**
lifecycle, build and tests, **X** dead code, **Arch 1–6** its Architecture
section. IDs marked *(new)* — R14, R15, P8, P9, D3, D4, L15, S1–S15 — were
found during remediation and are defined in this file.

## Commits

### Wave 1 — correctness and safety

**`bea6330` fix(transport)** — T4, T6 (stale replay, remote wakeup), T7.
- One in-flight USB transfer (≤ 256 B) cannot be cancelled on port open.
- The first frame after a UART overflow is dropped on purpose.
- Hardware: reopening the USB port delivers no stale frames.

**`6eb4fa1` fix(wifi)** — T8.

**`c9a3a0c` fix(tcp)** — T1, T2, T3 (auth deadline and keepalive), T5, T6
(banner), T9, R4 (writers in `main.cpp`), L8.
- Relies on lwIP `shutdown()` waking `select()` (from reading lwIP source;
  worst case a 100 ms reap delay).
- A permanently failing `select()` keeps the bridge task alive but idle.
- The 15 s boot WiFi wait could now be dropped.
- Hardware: TCP client drop and reconnect.

**`707ce1b` fix(macro)** — D1a–D1c, D2, L5, R5 (MX part), L2/L3 (macro).
- MXW/MXA/MXD acks confirm the RAM update; the flash commit follows on the
  `macro_persist` task, so power loss within milliseconds loses that change.
- F-key macros queue with depth 4; a fifth rapid press is rejected and logged.
- About +13 KB internal RAM (static worker and persist stacks, 4.9 KB blob
  buffer). Unit-test fixtures get a live macro worker.

**`9aaf49d` fix(radio)** — R1, R2, R3, R4 (RadioManager writers), R10, R11,
P5 (PC, TC).
- R1: RX is a barrier that drops queued TX frames; a wire lock makes the
  drainer's cancel check and UART write atomic against the queue-full RX
  direct write. Lock order: dispatch → wire → enqueue; nothing sleeps under
  either.
- A queued RX reports success at enqueue time; the drainer ignores the UART
  write result (pre-existing).
- R11 boot-sync re-run lives in `BootSyncGate.h`.
- Hardware: RX after a queued TX.

**`1d3bb8d` fix(cat): VFO/RIT/mode/status** — P2, P3, P4 (its files), P7.
- Frequencies outside 30 kHz–60 MHz are rejected. This assumes the radio
  always reports base frequencies (the transverter offset is applied in
  firmware).
- An FA/FB answer that differs from a local set within 300 ms is ignored;
  the pending window covers all local sources.
- With AI off, ReceiverProcessing queries reach the radio once per 5 s TTL
  instead of being answered with fabricated values.
- SP is the split-*setting* status and no longer changes split.
- RU/RD are relative steps, per the spec.

**`3e5640f` fix(input)** — I1a, I1b (finished by R15 in `7b13f4c`), I1c, I2a,
I2c, I3, I6, L2/L3 (input).
- I1c was real: a late-drained tap became a TX2 tune pulse.
- I2a also fixes a burst counter that was never reset and blocked reverse
  turns.
- A long hold never also counts as a short press.
- MOX with the panel unlocked sends RX during any TX, including a CAT-started
  one; with the panel locked it can only end a TX the panel started.
- Hardware: MOX tap, hold and lock paths; the 10 ms encoder burst window.

**`b929814` fix(cat): read classification** — P1a–P1g, P5 (MG, ML); also
carries `1d3bb8d`'s tests.
- MR reads in AI2 now go to the radio with no fabricated fallback (old code
  said the radio answers MR unreliably there). Hardware: MR read under AI2.
- Out-of-spec client selectors (e.g. `AG1;`) are rejected Sets.
- Some smoke tests send spec-invalid Sets (`SQ050;`, `VG050;`, `AG100;`) that
  are now rejected; `test_command_sequencing` asserts ≥ 4 radio sends.

**`c29407d` build** — L1, L7, L9, L10, L13, T4 (UART ISR in IRAM).
- `kconfgen` on the new defaults reproduces the local sdkconfig except WiFi
  credentials (kept out of git); `gen_esp32part` accepts the 16 MB table.
- Coredump raises the ISR stack to 2096 B.
- NVS stays at 24 KB with the same offset, so no erase-flash is needed.

**`cafd890` tools: WSL syntax-check script.**

### Wave 2 — structural

**`b052c69` refactor(transport)** — Arch 4: one `CatFrameAssembler` for UART,
USB CDC and TCP; unused CDC API removed.
- Old and new framers matched on 2,000 random host byte streams.
- CDC now buffers one 128 B read chunk at a time; the rest stays in the
  TinyUSB FIFO. Hardware: check with a real USB CAT application.

**`5fe52d7` feat(cat): generated spec table** — Arch 2 part 1.
- `CatSpecTable.h` replaces CatReadForms' hand list, CatParser's set-only
  list and `setToReadMap`.
- Old and new classification compared over 49.9 M generated frames: radio
  side identical. Three local cases now follow the spec: AS032–039 is a Set,
  MR 310–399 is rejected, MR reads are space-padded.
- RO/BS/SN no longer auto-confirm (not in the spec).

**`f164f2c` refactor: dead-code sweep** — X1, T10, L15, L13 leftovers.
- 66 files, −6,328 lines: AntennaSwitch, Audio, `radio_constants`, the ANT
  toggle, unread Kconfig options, dead per-component test CMakeLists.
- The CMake changes need a real reconfigure in both build modes;
  `dependencies.lock` will drop cjson, usb and esp_websocket_client.

**`dfb87f8` refactor(radio): RadioTxScheduler** — Arch 1 step 1, R8, R4
leftovers.
- RadioTxScheduler owns every radio UART write, including the former
  queue-bypassing paths. RadioManager.cpp 2980 → 2578 lines.
- R8: errors are attributed from a wire-time `LastRadioWrite` record. Lock
  order dispatch → wire → enqueue; the last-write lock is a leaf. Residual: S8.
- Hardware: boot-sync pacing, RX while keyed, PS0 gate, `?;` routing under
  CDC0 cache polls.

**`f8bce6b` refactor(panel): ButtonHandler tables** — Arch 3.
- ButtonHandler.cpp 2313 → 1245 lines; one table serves the edge and poll
  paths.
- Visible changes: NTCH/NR/RIT/XIT/NB/ENT long press acts while held; PROC
  0x0E polls like 0x08; POWER long press works with the interface off and on
  a locked panel (PS0); VOX sends `VD%04d;`. Open behaviour questions: S10.

**`5098c2e` refactor(radio): collaborators** — Arch 1 steps 3–4, R14, R5
(tuner band).
- PowerSession, TxSafetyMonitor, QueryOriginRouter, BandTunerPolicy
  extracted; RadioManager.cpp 2578 → 1901 lines.
- R14 fixed with `LocalPowerOnLatch`; a test proves two boot syncs for radio
  PS1, local PS0, local PS1, radio PS1.
- R5: the tuner-band save reuses NvsManager's `nvs_save` worker with
  notification bits; `setNvsManager` is typed. No test fails on the old code
  (S13).

**`6c186bf` feat(cat): spec-validated Sets** — Arch 2 part 2, P8 (QR, VD), P9.
- Sets rebuilt from parsed fields for EX, EQ, UR/UT, SC/SS/SU, AS, VS0–2, VD,
  SD, QR, MK, UP/DN; ME is rejected. Malformed Sets get `?;` instead of
  reaching the radio (verified: the dispatcher sends `?;` to the local source
  when a handler returns false).
- QR/VD answer from cache or forward. Still raw: MW, LK (S12); BY/RS (P8).

**`7b13f4c` refactor(panel): PanelUiController and DisplaySink** — Arch 1
step 2, R6, R9, R15.
- PanelUiController owns UIState under the dispatch lock; DisplaySink is the
  single display writer and honours `UIDE0`. RadioManager.cpp 1901 → 1220.
- No lock-holding panel path sleeps or waits on the radio (the XVTR macro is
  `Scope::Unlocked`; F-keys are async).
- Visible: `UIDE0` now also silences popups, UIBL, UIPS and mirroring.
- Residuals: S14, S15.

**`8908e6c` refactor: owned singletons, cleanups** — Arch 5 option B, L14
(test leakage), S3, S4, S5, S9, S11.
- RadioManager owns MacroStorage and ExtendedMenuState; tests build their own
  (`initRamOnly`, no NVS).

**`a5318f0` fix(spec)** — S1: errors in the spec JSON fixed at the source; SP
Set 2 added per the manual; the generator's QUIRKS mechanism removed.

**`3706b39` refactor(usb): remove the DTR GPIO mirror.**
- `UsbCdc` copied the host's DTR to `PIN_USB_DTR` = GPIO19, which is the
  native USB D- line (ARCI-PCB J2 → U3 → GPIO19/20), so it drove nothing.
  DTR port-open/close detection is unchanged.

## Open items

### Need a decision

- **T3** TCP CAT defaults to an empty auth token with a 0.0.0.0 bind.
- **P8** `BY00`/`RS0` are still fabricated; forwarding BY adds polling load.
- **P5** PS9 is still rejected; enabling it needs the wake sequence verified
  on hardware.
- **S7** ADCHandler is a no-op 50 Hz task (4 KB stack, prio 5, holds ADC1):
  delete it or give it a job.
- **S10** Panel behaviour: SPLIT acts on key-down while PRE/ATT/XVTR/CLR act
  on key-up (TCA8418 `isPressed` is true on key-up); F-keys check only the
  panel lock, not interface-off, and never discard a blocked press; MODE
  long-press fallback uses VFO A's frequency, short press the RX VFO's; VOX
  delays 500/1000 ms are off the spec's 150 ms grid.
- USB RTS → PTT could replace the removed DTR mirror.

### Follow-ups

- **L7** Commit `dependencies.lock` after the first Windows build.
- **S2** Run `tools/gen_cat_spec.py --check` in a pre-commit hook or CI.
- **S6** The encoder wake semaphore is only given by `stop()`, so the knob is
  sampled on the 50 ms timeout and `LIVE_UPDATE_INTERVAL_MS=15` has no effect.
- **S8** R8 residual: the record is the last frame written, so a reply to
  frame N that arrives after N+1 is written is blamed on N+1; the
  pending-request ring also holds cache-answered queries, so another client's
  same-prefix entry within 2 s can win. A full fix needs an in-order window
  of frames awaiting a reply.
- **S12** Raw-forward leftovers: MW is still forwarded raw, and RadioCore
  tests send a 38-char MW (check against the MW shape corrected in
  `a5318f0`); LK Set accepts `LK1;` and any P2, LK read answers a fabricated
  `LK00;`. Reads that still forward the raw frame (FA/FB, EQ, MR, SS/SU, EX)
  are parser-validated.
- **S13** Test gaps: the VS3/VS4 answer test does not require forwarding; R5
  has no test that fails on the old code.
- **S14** The VFO encoder (`EncoderHandler`) computes the new frequency from
  cached state outside the dispatch lock.
- **S15** Panel key handlers and encoder detents now hold the dispatch lock
  (2 s timeout; a key handler still runs on timeout). Watch for
  `lockDispatch timeout` under heavy CAT plus key traffic.
- **L14** remainder: vacuous asserts; no MacroStorage, MX or NvsManager tests.
- Not started from the audit: R7, R12, R13, P6, I2b, I2d, I4, I5, I7, I8, L4,
  L6, L11, L12.

## Validation gate

Covers both waves.

- [ ] `idf.py fullclean`, then `idf.py build` — production config.
- [ ] Flash and boot: log shows 16 MB flash and partitions nvs / phy_init /
      factory / coredump; WiFi credentials, macros and EX cache survive.
- [ ] Test build: `CONFIG_RUN_UNIT_TESTS=y`, build, flash, read the Unity
      summary on the monitor.
- [ ] Hardware checks listed per commit above.
