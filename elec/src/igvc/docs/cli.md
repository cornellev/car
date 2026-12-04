# IGVC laptop CLI

`host/igvc_cli.py` stands in for the main controller SBC. It sends drive commands to the peripheral
controller (PC) over USB and shows the PC's telemetry.

## Setup

You need Python 3.10+ and pyserial:

```sh
pip install pyserial
```

Flash the firmware (from `elec/`), then plug the PC into the laptop over USB:

```sh
just flash igvc
```

## Running

From `elec/src/igvc/`:

```sh
python3 host/igvc_cli.py                       # interactive
python3 host/igvc_cli.py --watch               # telemetry only, never commands anything
python3 host/igvc_cli.py --port /dev/ttyACM0   # pick the port yourself
```

| Option | Meaning |
| --- | --- |
| `--port` | Serial port. Without it, the CLI finds the one Pico on USB (vendor ID `0x2E8A`), and exits if it finds none or several. |
| `--period` | Seconds between resent commands, default `0.05`. Must be under `0.2`, the firmware's command timeout. |
| `--watch` | Only print telemetry. Safe to run with the car powered, since it never sends a command. |
| `--keys` | Start straight in keyboard drive mode. |
| `--steer-step` | Steering pulses per A/D press in keyboard mode, default `50`. |
| `--repeat-delay` | Keyboard mode, in terminals that can't report key releases: seconds a newly pressed key counts as held before its auto-repeat starts. Default `0.6`. |

## Commands

| Command | Effect |
| --- | --- |
| `speed <x>` | Set the drivetrain speed and start sending it. |
| `left <n>` | Turn steering left by `n` stepper pulses. Sent once. |
| `right <n>` | Turn steering right by `n` stepper pulses. Sent once. |
| `steps <n>` | Turn steering by `n` pulses: positive right, negative left. Sent once. |
| `go` | Start sending the current speed. |
| `zero` | Set the speed to 0, and keep sending. |
| `stop` | Send `X` and stop sending. The drivetrain coasts, and steering stops and disables. |
| `status` | Print the latest telemetry and how old it is. |
| `watch` | Print telemetry continuously until you press Enter. |
| `keys [n]` | Keyboard drive mode (below). `n` is pulses per A/D press. |
| `help` | List the commands. |
| `quit`, `q`, `exit` | Send `X` (if anything was commanded) and exit. Ctrl-C and Ctrl-D do the same. |

- **Speed** is clamped to `[-1, 1]`. The sign is the direction and the magnitude is the PWM duty
  on SV, shared by both motors. Below about `0.06` (0.3 V of 5 V), the BLD-510B doesn't turn the
  motor.
- **Steering** is open loop, with no encoder, homing or travel limit. Moves are relative and add
  up: `left 200` twice turns 400 pulses. Position counts from wherever the steering was at boot.
  Keep track of where it is, and don't drive it into the mechanical stops.

The CLI resends the speed every `--period` seconds while it's sending, because the firmware lets
the drivetrain coast if no command arrives for 200 ms. Steering commands are never resent, since
each one is a relative move.

## Keyboard drive mode

`keys` (or `--keys` at startup) drives the car from the keyboard:

| Key | Effect |
| --- | --- |
| `W` / `S` (hold) | Drive forward / backward at the current speed level. The wheels stop when you let go, or if you hold both. |
| `A` / `D` | Steer left / right by `--steer-step` pulses per press. Holding the key repeats. |
| `E` / `Q` | Raise / lower the speed level by 0.05 (0 to 1, starting at 0.10). Applies immediately while driving. |
| `Esc`, `X`, Ctrl-C | Stop the car (sends `X`) and go back to the prompt. |

Most terminals don't report key releases. In those, a release is guessed instead:

- **Terminals with the kitty keyboard protocol** (kitty, foot, WezTerm, Ghostty, recent
  Alacritty) report the release itself, so the wheels stop as soon as you let go. The CLI
  turns this on automatically and prints `key releases: reported by the terminal`.
- **Other terminals** (GNOME Terminal, Konsole, xterm, VS Code, most SSH sessions) only repeat a
  held key. The CLI counts W or S as released once the repeats stop for 0.15 s. A key also
  counts as held for its first `--repeat-delay` seconds (default 0.6), because repeats don't
  start until the keyboard's repeat delay (500 ms on GNOME) has passed. So a quick tap drives
  for up to 0.6 s. If a held key stutters at the start, raise `--repeat-delay`.

One status line updates in place:

```text
FWD  speed +0.20 (level 0.20)  steer   +100 pulses (right)  |  board pos   +100 left    +0 link on
```

`steer` is the steering commanded in this keys session. `board pos` is the board's count since
boot, and `left` is the pulses still to go in the current move.

## Example session

```text
igvc> status                  # telemetry is arriving
steer pulses      +0  remaining     +0  link idle  (40 ms ago)
igvc> right 300               # steering turns 300 pulses right
igvc> left 300                # and back to where it started
igvc> speed 0.2               # forward, slowly
igvc> speed -0.2              # reverse: about 1 s at zero first, then backwards
igvc> stop                    # the car stops
```

## What happens on the car

1. **Steering.** Each step command ramps the stepper up to at most 17.5 kHz and back down
   (`STEPPER_MAX_FREQ_HZ`, `STEPPER_ACCELERATION`). The first one after boot or `stop` enables the
   DM542T and waits 200 ms before the first pulse. The driver then stays enabled, holding
   position, until `stop`.
2. **Reversing.** The BLD-510B must stop before its direction changes. A speed with the other sign
   holds the motors at zero for 1 s (`BLDC_REVERSE_DWELL_MS`), then reverses.
3. **Timeout.** 200 ms without a valid command lets the drive motors coast. Steering finishes its
   current move and holds there. The status LED (GPIO 25) is on while commands are arriving.

## Reading telemetry

The PC sends telemetry every 100 ms, whether or not commands are arriving. The CLI shows it as:

```text
steer pulses    +412  remaining    -12  link active
```

| Field | Meaning |
| --- | --- |
| `steer pulses` | Stepper pulses sent since boot, positive right. These are counted, not measured, so missed steps don't show up here. |
| `remaining` | Pulses left in the current move. |
| `link` | `active` while the firmware is receiving commands, `idle` otherwise. |

## Protocol

To talk to the PC from other code, such as the real SBC, reuse `host/igvc_protocol.py`, or see
`README.md`. In short, it uses plain text lines: `D <speed>`, `S <steps>` and `X` go in, and
`T <position> <remaining> <link>` comes out. You can also drive it by hand from any serial
terminal.

## Tests

From `elec/`, `just test-igvc` runs the firmware's host tests and the Python protocol tests
(`host/test_igvc_protocol.py`).
