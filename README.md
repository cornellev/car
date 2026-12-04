# car

Monorepo for Cornell Electric Vehicles' Urban Concept car

- `elec/`: RP2040 board firmware
- `cev-lib/`: shared libraries: chuds (the car's CAN-FD protocol) and the MCP251863 driver
- `telem/`: telemetry on the Pi: CAN to shared memory, and ROS 2 over Tailscale
- `auto/`: autonomy (placeholder)
- `vendor/`: pico-sdk submodule

## Getting started

Clone, then fetch the pico-sdk submodule and the one nested submodule it needs:

```sh
git clone https://github.com/cornellev/car.git
cd car
git submodule update --init
git -C vendor/pico-sdk submodule update --init lib/tinyusb
```

Set up the tools with the script for your OS in `elec/setup/` (see
[elec/README.md](elec/README.md)), or run `nix develop`.

## Build and test

```sh
just check            # build all firmware, then run the tests (macOS and Linux)
just test             # run the tests
just lint             # clang-tidy, as ci runs it
just elec build       # build all firmware
just elec flash <board>
```

`just` runs CMake with one of two presets, saved build setups in `CMakePresets.json`:

- `firmware` builds the RP2040 firmware into `build/firmware`.
- `host` builds for your own computer into `build/host`: the chuds tests, plus on Linux its
  examples and tools and `telem/shm`'s writer. It isn't available on Windows.

To run CMake directly:

```sh
cmake --preset firmware && cmake --build --preset firmware
cmake --preset host && cmake --build --preset host && ctest --preset host
```

CI runs on every push:

- build: all firmware
- test: the host tests, including chuds' tests over `vcan0`, Linux's virtual CAN interface
- format: `treefmt --ci`, which fails if any file isn't formatted. Run `nix fmt` to format
- flake: `nix flake check`, which checks that the nix setup evaluates
- lint: `just lint`, with every clang-tidy warning counted as an error

## Electrical

See [elec/README.md](elec/README.md)

## Telemetry

See [telem/README.md](telem/README.md)

## Autonomy

See [auto/README.md](auto/README.md)

## Shared libraries

See [cev-lib/README.md](cev-lib/README.md)
