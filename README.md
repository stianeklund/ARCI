# ARCI (Amateur Radio Control Interface)

![arci_text_white_softblack](assets/arci_text_white_softblack.svg)

What originally started as a big monolithic Arduino project that grew over the years, being naive I decided to try to port it to ESP-IDF back in 2024, which was a huge undertaking.
Rewriting it from scratch would have been easier.. oh hindsight.

2025 consisted of refactoring the codebase, gradually rewriting from the old C / Arduino API to newer C++, and to make the project follow the ESP-IDF component structure.
Lots of scope creep and hardware-related work proceeded throughout 2025. I think I must have squashed and merged 300 to 500 commits? LOTS of rebasing.

Now, enough talk, what is ARCI? It is effectively firmware that emulates a Kenwood TS‑590SG.
ARCI works as a smart CAT command router that provides source‑aware command routing, compatible with most common amateur radio applications, e.g. (N1MM, Hamlib, Omnirig, WSJT-X, HRD, fldigi, etc.).

The ARCI project came about as a means to be able to more easily share the serial port from my radio.
Strictly speaking, it was created to allow me to more easily share the serial port of my RemoteRig box (semantics..).


Problem:

Most serial splitting solutions are software-based, and depending on your use case & setup certain applications can poll the living daylights out of the radio (yes I'm looking at you OmniRig).
To try to reduce the amount of traffic, and ultimately command collision between the radio and the RemoteRig / serial port, I began implementing a cache-based system.
This evolved into what is now a TTL-based caching system, which works pretty darn well.

Each parsed CAT command uses time-based validity. Certain CAT commands have different TTL's.
Both outgoing and incoming commands are timestamped and validated.
It supports up to four concurrent interfaces for CAT control (2x USB CDC, 2x TPC/IP). (This is where the sourced based command routing comes in handy).

## Related Projects

* [ARCI-PCB](https://github.com/stianeklund/ARCI-PCB)
* [ARCI-Display](https://github.com/stianeklund/ARCI-Display)
* ARCI-Enclosure (Not yet published)

## Features

- **Multiple Interface Support**: TS‑590SG CAT emulation over USB‑CDC, TCP/IP network, and UART (for external displays, see the ARCI-Display project)
- **Source‑aware routing**: USB/TCP/Display↔Radio
- **Quad Interface**: Radio UART, USB‑CDC, TCP network, and Display UART2 with zero‑heap
- **Cache System**: TTL-based query caching reduces radio traffic by serving fresh data from cache
- **Independent AI Modes**: Each interface (USB CDC0/CDC1, Tcp0/Tcp1, Display) maintains separate AI mode settings
- **Hardware Controls**: Rotary encoder, buttons, and ADC inputs
- **Direct Architecture**: Improved performance and maintainability

## Architecture Overview

```
USB/TCP/Display/Radio → main.cpp → RadioManager.getCATHandler()
    ↓
CATHandler → CatParser → CommandDispatcher → SpecializedHandlers
    ↓
RadioManager (state + I/O + cache)
    ↓
USB/TCP/Display/Radio responses (source-aware routing)
```

**Key Components:**
- **RadioManager**: Central component owning CommandDispatcher and CATHandlers
- **ButtonHandler**: Uses RadioManager directly for button operations
- **EncoderHandler**: Uses RadioManager directly for frequency tuning
- **ADCHandler**: Uses RadioManager directly for gain/control updates

## Hardware

- ESP32‑S3: see my custom PCB design [ARCI-PCB](https://github.com/stianeklund/ARCI-PCB)
- Kenwood TS‑590SG (could technically support other command sets)
- Rotary encoder, buttons, potentiometers.

## Advanced Features

- **Event-Driven State Sync**: No internal polling; state updates come from radio AI modes, client queries, and auto-readback after SET commands
- **External Display Support**: Complete TS-590SG emulation via UART2 for displays/controllers
- **TTL-Based Cache System**: Reduces radio traffic by serving cached responses when data is fresh
- **Unified Command Processing**: Both USB and Display use identical CAT command pipeline

## OpenRRC server extensions

With a compatible OpenRRC control unit and radio-side OpenRRC server, ARCI can use
the server's own commands. They travel through the control-side RRC to the server,
which answers them without forwarding them to the physical radio. There is no CAT
or UI command for them, and nothing is written to flash.

**Opt-in (default off).** Enable `RADIOCORE_OPENRRC` ("OpenRRC server extensions",
RadioCore options in menuconfig). It is a build-time setting. With it off, ARCI
never sends an OpenRRC frame.

### Temporary audio mute (RRM)

- The AF push button keeps its existing function: mute sets AF gain to 0, unmute
  restores it. With the option on, the same press also sends `RRM1;` (mute) or
  `RRM0;` (unmute). The frame always follows the button's own mute latch (an
  absolute set or clear, never a toggle of the RTP state). The latch and the RTP
  mute are not forced to match; another controller can change the RTP mute
  independently. An accepted AF gain adjustment clears the local mute latch and
  sends `RRM0;` unless the override is confirmed off or a clear is already awaiting
  its reply. It does not change the server's saved audio setting.
- The mute is two-way. It silences **transmit audio** too: while it is active, FM
  sends a dead carrier and SSB sends no audio.
- The server answers `RRMxy;` (x = override, y = effective audio off, each 0 or 1).
  ARCI updates its known state only from a reply that matches an outstanding
  request and arrives within 5 s of it. Replies are not forwarded to CAT clients
  or the display; the state is logged at INFO.
- When the radio confirms a power-on (its `PS1` answer, the same moment as the boot
  sync) ARCI queries `RRM;`. With no reply after about 2 s it repeats, 3 queries in
  total, then leaves the state **unknown**. A confirmed state stays until power-off.
- Nothing is sent while the radio is off or a user power-off is pending.
- An `RRM` frame from a CAT client, the panel or a macro is never forwarded to the
  radio (the sender gets `?;`).

**Safety.** ARCI cannot detect what is on the radio UART or identify the server.
**Enable the option only with a compatible OpenRRC control unit and radio-side
OpenRRC server.** A stock server might forward `RRM` to the physical radio. With a
radio attached directly, ARCI sends `RRM` to that radio. ARCI cannot tell a genuine
reply from one that imitates it. The existing AF gain `AG` commands go to the radio
as before.

## Display Interface (UART2)

See: [ARCI-Display](https://github.com/stianeklund/ARCI-Display)

The firmware provides a complete virtual TS-590SG interface on UART2 for external displays:

**Features:**
- **Complete CAT Compatibility**: All TS-590SG commands work identically to USB interface
- **Cached Responses**: Frequency, mode, and status queries return cached data when fresh
- **Real-time Updates**: Radio responses automatically forwarded to display
- **Smart Filtering**: Frequency updates suppressed during tuning to prevent flicker
- **Bidirectional Control**: Display can query AND control radio functions

**TX time limit:** ARCI ends a transmission that it commanded after 30 s. The display can
set another limit for SEND and DATA SEND with `UITLnnn;` (whole seconds, three digits,
`030` to `600`); ARCI confirms with the same frame. Only the display may set it. `UITL;`
is answered with the value in use and is allowed from the display, USB and TCP. The value
is not stored: after a restart ARCI uses 30 s until the display sends it again. TX Tune
always ends after 30 s, and so does any transmission that the radio no longer reports. One keyed at the radio itself has no limit.

**Use Cases:**
- External frequency displays with S-meter
- Remote control interfaces
- Logging applications
- Custom display projects

**Connection**: Standard 3.3V UART (9600-115200 baud, configurable)

## Network Interface (TCP)

The firmware provides CAT control over TCP/IP for network-based applications:

**Features:**
- **Complete CAT Compatibility**: All TS-590SG commands work identically to USB interface
- **Hamlib/rigctld Support**: Works with hamlib, flrig, WSJT-X, and other network CAT apps
- **Dual TCP Ports**: Independent Tcp0 (port 5001) and Tcp1 (port 5002) interfaces
- **Independent AI Modes**: Each TCP port maintains separate AI mode settings
- **Cached Responses**: Same TTL-based caching as USB for fast query responses
- **Single Client Enforcement**: One client per port (new connections replace old)
- **Strict Query-Answer Pairing**: Radio answers routed back to originating TCP client only

**Configuration:**
- **Port 7373**: Primary TCP interface (Tcp0)
- **Port 7474**: Secondary TCP interface (Tcp1, optional)
- Configure via `idf.py menuconfig` → TCP CDC Bridge Options
- Default: Enabled, configurable ports and buffer sizes

**Example Connection (Hamlib):**
```bash
# Direct connection to radio via TCP
rigctl -m 2014 -r localhost:7373

# Start rigctld daemon
rigctld -m 2014 -r localhost:7373 -t 4532
```

## Configuration

Use `idf.py menuconfig` to access RadioCore Options:

### Cache & State Sync
- **Auto-readback after SET**: After a local SET command (USB/Panel), the dispatcher sends the corresponding READ to the radio to confirm state. Suppressed automatically in AI2/AI4 modes where the radio broadcasts changes, and during active encoder tuning to prevent race conditions.
- **TTL-based cache**: Query responses are served from cache when fresh, with per-command TTL categories:
  - Real-time (500 ms): Meters and frequencies
  - Status (5 s): Status commands that change moderately
  - Static Config (30 s): Configuration commands that rarely change
  - A change of mode, DATA, IF filter, band or RX VFO marks the values that depend on it as unread, so the next query goes to the radio
- **No internal polling**: State sync relies on radio AI mode updates, client queries, and auto-readback

## Getting Started

1) Set up ESP‑IDF environment.
2) Wire hardware per your pin definitions.
3) Configure via menuconfig (optional):
   ```bash
   idf.py menuconfig
   ```
4) Build/flash and monitor:
   ```bash
   idf.py build
   idf.py flash monitor
   ```

## Tests

Unity tests cover parser + dispatcher + handlers, enable unity tests via menuconfig & build flash monitor.
Key areas: handler routing (no overlap), Local vs. Remote behavior, RadioState updates.

## Usage

Connect the USB‑CDC port to your PC CAT application. 
The firmware forwards Set/Read to the radio and returns Answer frames to the PC, updating internal state along the way.

## Documentation

- `docs/WIRING_DIAGRAM.md`: Hardware wiring reference.


## License

GNU General Public License v3.0 or later
