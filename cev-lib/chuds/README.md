# Centralized Hardware Unification Dictation Scheme (CHUDS)

The car's CAN-FD protocol. It is a C++23 library made only of headers, so there is nothing to build
separately: you include it. The same code builds for the RP2040 boards and for the VCU.

## System

- **VCU (vehicle control unit):** the car's main computer, a Pi or a Jetson. Only one is on the
  bus at a time. It connects through its own CAN board with an MCP251863 chip, using Linux's
  driver for that chip (`mcp251xfd`) and SocketCAN, Linux's standard CAN interface, which shows the
  bus as the network interface `can0`. It sends `BodyState`, is the only node that sends STOP, and
  collects telemetry.
- **RP2040 boards:** each has an MCP251863 CAN chip that it talks to over SPI. They send telemetry
  and switch their outputs from `BodyState`.

Each device on the bus is a node.

## Messages and nodes

**Provisional until the team ratifies the id table.**

Every message has an 11-bit CAN id, and the id alone says what the message is. A frame carries
only the message's body, up to 64 bytes, with no header. The top 3 bits of the id are the band,
and the low 8 bits are the subaddress. When two nodes send at once, the lower id goes first, so
the band sets the priority:

| Band      | Ids     | The subaddress is                                |
| --------- | ------- | ------------------------------------------------ |
| Emergency | `0x0NN` | the severity of a STOP                           |
| Command   | `0x1NN` | the node it's sent to, or a broadcast to every node |
| Telemetry | `0x2NM` | node `N` (high hex digit) and its message `M`    |
| Status    | `0x3NM` | node `N` and its message `M`, like Telemetry     |

So `0x210` is message 0 of node `0x10` (front_aux): its telemetry. Each body struct in
`catalog.hpp` owns its id as `kId`. The full layout is in [`docs/addressing.md`](docs/addressing.md).

| Node       | Node id | Telemetry id and fields                   | Drives from `BodyState`    |
| ---------- | ------- | ----------------------------------------- | -------------------------- |
| front_aux  | `0x10`  | `0x210`: rpm_left, rpm_right, steering    | turn L/R, headlights, horn |
| back_aux   | `0x20`  | `0x220`: rpm_left, rpm_right, brake       | turn L/R, wiper            |
| joulemeter | `0x30`  | `0x230`: voltage, current, power, energy  | none                       |
| devboard   | `0x40`  | none                                      | none                       |

The messages:

- **Telemetry:** each board sends its readings on its own telemetry id.
  - Every telemetry body starts with `ts`, the time in microseconds since that board booted. The
    boards' clocks are not synchronized.
  - `ts` is 32 bits, so it wraps back to 0 about every 71.6 minutes. To get the time between two
    readings, subtract them as unsigned 32-bit numbers, which stays correct across a wrap.
  - Wheel speeds are whole RPM, rounded to the nearest and capped at 65535. Boards count 32
    pulses per wheel revolution over the time actually measured.
  - A telemetry body is 12 bytes from each aux board and 20 bytes from the joulemeter. Senders and
    receivers must be built from the same `catalog.hpp`.
- **`BodyState` (`0x108`):** the VCU's one message for the car's lights, horn, and wiper, as a set
  of on/off bits sent to every board. Each board drives only the outputs it has.
  - The VCU must resend it whenever it changes and at least once a second. A board that hears no
    `BodyState` for 1 s goes to safe states: horn off, wiper parked, turn signals off, headlights
    left as they were.
  - Turn signals light only while its blink bit is on. The VCU toggles that bit, so every board
    blinks in step.
- **STOP (Emergency band, `0x000` is the most severe):** sent only by the VCU, with the sender and
  a reason. Every board goes to the same safe states and stays there until it is reset.
- **`StatusBlink` (`0x109`):** a broadcast that sets one board's status LED blink speed, as how
  long the LED stays on and then off, in ms. Its `node` field names the board, and every other
  board ignores it. Boards ignore 0 and go back to their default after a reset. Every dev board
  running `elec/src/devboard` has node id `0x40`, so one command reaches all of them.

## Bus settings

Every node must use the same settings, or frames fail with errors. They are defined once in
`frame.hpp` (`kNominalBitrate`, `kDataBitrate`, `kNominalSamplePoint`, `kDataSamplePoint`), and
`static_assert`s check the RP2040 driver's timing against them.

- **Two speeds.** A CAN-FD frame starts at the nominal rate, **500 kbit/s**, while nodes compete
  for the bus by id. Once one node has won, the data bytes switch to the data rate, **2 Mbit/s**.
- **80% sample point, in both phases.** A node reads each bit 80% of the way through it, after the
  signal has settled from the edge. The remaining 20% is slack that nodes use to stay in step with
  each other.

The RP2040 boards apply these in `Mcp251863Transport`. On the VCU, run this once from the repo root:

```sh
just cev-lib chuds install-can
```

It installs a service that brings `can0` up with these settings whenever it appears, at boot or
when a USB CAN adapter is plugged in. Rerun it after changing `frame.hpp`. It also applies the new
settings right away if `can0` is present.

The service reads the settings from `frame.hpp`, so the VCU can't drift from the boards. It runs
`ip link` with `bitrate`/`sample-point` for the nominal phase and `dbitrate`/`dsample-point` for the
data phase. `fd on` enables CAN-FD frames. `restart-ms 100` restarts the controller 100 ms after it
goes bus-off (see [Troubleshooting](#troubleshooting)), instead of leaving it off until someone runs
the command again.

If you bring `can0` up by hand, pass the same sample points. The kernel's defaults are 87.5% and
75%. With them, the Pi fails to read the frames boards send at the data rate, while the boards
still read the Pi's frames:

```sh
sudo ip link set can0 up type can bitrate 500000 sample-point 0.8 dbitrate 2000000 dsample-point 0.8 fd on restart-ms 100
```

## Bench setup

### Pi CAN board (RPi_CAN_V0.1)

The board's MCP251863 connects to the Pi's SPI0 through its 10-pin J1:

| J1  | Signal       | What it is                                       | Pi 5 header pin   |
| --- | ------------ | ------------------------------------------------ | ----------------- |
| 1   | GND          | ground                                           | 6                 |
| 2   | STBY         | standby: high puts the transceiver to sleep      | any GND           |
| 3-4 | nINT1, nINT0 | spare interrupt pins                             | not connected     |
| 5   | nINT         | interrupt: the chip pulls it low when it has news | 22 (GPIO25)       |
| 6   | +3V3         | the board's 3.3 V rail                           | not connected     |
| 7   | nCS          | SPI chip select                                  | 24 (GPIO8, CE0)   |
| 8   | SDO          | SPI data from the chip to the Pi                 | 21 (GPIO9, MISO)  |
| 9   | SDI          | SPI data from the Pi to the chip                 | 19 (GPIO10, MOSI) |
| 10  | SCK          | SPI clock                                        | 23 (GPIO11, SCLK) |

Nothing on the board holds STBY low. If J1 pin 2 is left unconnected, the transceiver stays asleep
and the board never joins the bus.

Power it with 12-48 V on J3 pins 1 (GND) and 2 (+48), or with a USB-A to USB-C cable. Its USB-C
port lacks the resistors that ask a USB-C charger for power, so a USB-C to USB-C cable gives it
none. Use one source, not both: USB and the board's 48 V to 5 V converter feed the same 5 V rail,
with no diode between them. With power applied, J1 pin 6 reads 3.3 V.

A Pi's USB ports share one current limit, so RPi_CAN and several boards on the same Pi may knock a
board off USB. If that happens, power RPi_CAN from J3 or a separate USB charger.

Linux looks for the board only once, when the device tree overlay loads. The overlay is the config
that tells Linux the chip is on SPI0, so power the board first. To load it without a reboot:

```sh
sudo dtoverlay mcp251xfd spi0-0 interrupt=25 oscillator=40000000
```

To load it at every boot, add `dtoverlay=mcp251xfd,spi0-0,interrupt=25,oscillator=40000000` to
`/boot/firmware/config.txt`.

### Wiring the bus

- Connect CAN_P to CAN_P and CAN_N to CAN_N by name, never by pin number. RPi_CAN's J3 has pin 3
  CAN_N and pin 4 CAN_P, and other boards put them the other way round. A swapped node neither
  hears the bus nor is heard by it.
- Terminate the bus at exactly its two ends. RPi_CAN's termination (R3/R4, 62 ohm each) is always
  fitted, so put it at one end. With only one termination, frames fail at the 2 Mbit/s data rate.
  Every other board's design fits the same termination, but check the board itself, since one dev
  board was built without it. Put one terminated board at the other end, and any board without
  termination in the middle.
- Plugging CAN wires into a live bus can briefly push a node into error-warning or error-passive
  (see [Troubleshooting](#troubleshooting)). It clears on its own.
- Which boards reach the bus on USB power alone is in the boards table in
  [`elec/README.md`](../../elec/README.md#boards).

### Troubleshooting

Every CAN controller counts its send and receive errors. As the counts rise it moves through these
states:

- **error-active**: normal
- **error-warning**: the counts passed 96, still normal on the bus
- **error-passive**: the counts passed 127. The node still sends, but can no longer flag other
  nodes' frames as bad
- **bus-off**: the send count passed 255. The controller disconnects itself from the bus until it
  is restarted

`ip -details -statistics link show can0` on the Pi, or `bus.status()` on a board, shows the state
and both counts.

- **`Failed to read Oscillator Configuration Register (osc=0x00000000)`** or `osc=0xffffffff` in
  `dmesg`: the Pi got no answer over SPI. Check the board's power and the J1 cable. If the board
  was powered after Linux looked for it, retry with
  `echo spi0.0 | sudo tee /sys/bus/spi/drivers/mcp251xfd/bind`.
- **A flood of `CRC read error` in `dmesg`**: the board lost power while `can0` was up. Run
  `sudo ip link set can0 down`, restore power, unbind and bind as above, then bring `can0` up.
- **Error counters at `tx 128 rx 0`**: the node sent and nobody acknowledged. The other nodes are
  not connected, swapped, or unpowered. When both ends show it, CAN_P and CAN_N are swapped at one
  of them.
- **`can0` goes bus-off as soon as a board joins**: most likely the bus has only one termination.
  Check that the far end board has its resistors.
- **Frames from boards fail at the Pi but frames from the Pi reach the boards**: `can0` was brought
  up with the kernel's default sample points. See [Bus settings](#bus-settings).

## Usage

Include `chuds/chuds.hpp` plus the transport for your platform, then do everything through a
`chuds::Bus`. Start from working code, which is compiled in CI and can't go stale:

- **RP2040 board:** [`template-project/main.cpp`](../../elec/src/template-project/main.cpp) is the
  starting point. [`front_aux/main.cpp`](../../elec/src/front_aux/main.cpp) is a full board that
  sends telemetry and applies `BodyState`.
- **VCU:** [`examples/chuds_demo.cpp`](examples/chuds_demo.cpp) sends a `BodyState` and prints
  what arrives over SocketCAN.

Things to know:

- **Nothing received, or a broken bus.** When `recv()` returns no message, its error says why.
  `Empty` only means nothing is waiting. `chuds::is_fault()` says whether the error is a real
  problem, such as the bus going off, and is false for `Empty`.
- **Reading a message.** Use `catalog_body<T>(m)` to read message `m` as the body struct `T`. It
  returns the struct only when `m` really is a `T`: its id is `T::kId`, and its length is `T`'s
  size padded up to a valid CAN-FD length. It and `bus.send(body)` take only structs listed in
  `AllMessages` in `catalog.hpp`. `body_as<T>` does the same check for any body struct, and is
  meant for tests.
- **Waiting for messages.** On the VCU, `bus.open("can0")` connects and `bus.wait(timeout)` sleeps
  until a frame arrives. Boards have neither: a board checks the chip for new messages on every
  pass of its main loop.
- **Checking sends.** A message sent on a timer, like telemetry, can ignore `send()`'s result,
  since the next send replaces a lost one. A one-time command such as STOP should check it.
- **Bus health.** On a board, `bus.status()` returns the controller's error state (`Active`,
  `Passive`, or `Off`, see [Troubleshooting](#troubleshooting)) and its error counts.
  `cev::CanHealth` in `elec/src/common` prints them once a second while the state isn't `Active`.
  On the VCU, `ip -details -statistics link show can0` shows the same.

## Files

The headers are in `include/chuds/`, and everything is in namespace `chuds`.

| File                      | Use it for                                                                 |
| ------------------------- | -------------------------------------------------------------------------- |
| `chuds.hpp`               | Include this one. It pulls in everything except the two transports        |
| `bus.hpp`                 | Sending and receiving messages, and checking the bus's health (`Bus<T>`)   |
| `catalog.hpp`             | The car's nodes, and each message's body struct and id                     |
| `catalog_format.hpp`      | Printing a message as one readable line, for logs and debugging            |
| `message.hpp`             | Turning a struct into a message, and reading a message back into a struct  |
| `transport.hpp`           | The send and receive errors, and which of them mean real trouble           |
| `frame.hpp`               | A raw CAN-FD frame, and the bus settings                                   |
| `ids.hpp`                 | The 11-bit CAN id: band and subaddress, and helpers to build ids           |
| `mcp_transport.hpp`       | Connecting to the bus on an RP2040 board                                   |
| `socketcan_transport.hpp` | Connecting to the bus on Linux (the VCU)                                   |

The id layout and message format are in [`docs/addressing.md`](docs/addressing.md). The rules for
writing a body struct are in [`docs/serialization.md`](docs/serialization.md).

## Build

This builds for your computer, not the board, so it needs a C++23 compiler: the Xcode Command Line
Tools on macOS, or g++ on Linux (`elec/setup/setup-linux.sh` installs it). It isn't set up for
Windows. Firmware builds on Windows don't need it.

Run these from `cev-lib/chuds/`, or prefix them with `cev-lib chuds` from the repo root
(`just cev-lib chuds test`):

```sh
just build     # configure and build
just test      # build, then run the tests (written with doctest)
just clean
```

Some tests send real frames through `vcan0`, a virtual CAN interface Linux provides for testing
without hardware. They skip when `vcan0` is missing. Set `CHUDS_REQUIRE_CAN=1` to make that a
failure instead, as CI does.

The build goes to `build/host/` at the repo root. The demo needs Linux and `vcan0`. From the repo
root:

```sh
just cev-lib chuds vcan-up
./build/host/cev-lib/chuds/examples/chuds_demo recv vcan0     # one terminal
./build/host/cev-lib/chuds/examples/chuds_demo send vcan0     # another
```

## Bench tool: chudsctl

For bench testing on Linux, `chudsctl` (`build/host/cev-lib/chuds/tools/chudsctl` from the repo
root) sends and prints messages by name. The interface defaults to `can0`, and `-i` picks another:

```sh
./build/host/cev-lib/chuds/tools/chudsctl dump                   # print every message, decoded
./build/host/cev-lib/chuds/tools/chudsctl body headlights left   # hold a BodyState until ctrl-c
./build/host/cev-lib/chuds/tools/chudsctl blink all 100          # every node's status LED: 100 ms on, 100 ms off
./build/host/cev-lib/chuds/tools/chudsctl stop                   # STOP, latches until boards reset
```

`body` takes any of `headlights left right hazards horn wiper`. `blink` takes `front_aux`,
`back_aux`, `joulemeter`, `devboard`, or `all`.
