# TinyMPC on Crazyflie

Build the [TinyMPC controller](apps/controller_tinympc_eigen/) against unmodified [Bitcraze firmware 2026.08](https://github.com/bitcraze/crazyflie-firmware/releases/tag/2026.08). One hardware profile selects the board, vehicle model, motor mapping and precomputed solver data.

## Choose your hardware

| Crazyflie 2.1 setup | Profile | Model mass | Firmware file |
| --- | --- | ---: | --- |
| Brushed, original 2.1 propellers, no decks | `brushed` | 29 g | `build/brushed/cf2.bin` |
| Brushless, standard legs, no decks | `brushless` | 34 g | `build/brushless/cf21bl.bin` |
| Brushless, AI-deck, Flow deck and guards | `brushless-lab` | 45 g | `build/brushless-lab/cf21bl.bin` |

**Choose by hardware, including the payload.** Both brushless builds produce a file named `cf21bl.bin`. Keep the profile directory with the file. For brushless guards without decks or a single deck, see [custom parameters](apps/controller_tinympc_eigen/README.md#custom-parameters).

## Build

Install Git, GNU Make, Python 3, a native C compiler and the Arm GNU embedded toolchain with C++ support (`arm-none-eabi-g++`). See [Bitcraze's setup guide](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/building-and-flashing/build/) for Linux, macOS and Windows via WSL. On Ubuntu 24.04, install the build tools with the following commands.

```sh
sudo apt-get update
sudo apt-get install git build-essential python3 gcc-arm-none-eabi \
    libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
```

Clone the repository and its dependencies into a path without spaces.

```sh
git clone --recursive https://github.com/TinyMPC/tinympc-crazyflie.git
cd tinympc-crazyflie/apps/controller_tinympc_eigen
```

Run **one** command for your setup.

```sh
make PROFILE=brushed         # Crazyflie 2.1
make PROFILE=brushless       # Crazyflie 2.1 Brushless with legs
make PROFILE=brushless-lab   # Brushless with both decks and guards
```

Plain `make` selects `brushless-lab`. This profile preserves A²R's motor commands and input bounds. It turns off Bitcraze battery compensation for the whole build, including PID. All other profiles use compensation. See [motor output](apps/controller_tinympc_eigen/README.md#motor-output) for details.

Each profile has its own build directory. You can switch profiles without cleaning or regenerating parameters. The final line prints the firmware path. Building leaves the aircraft untouched.

**Upgrading from an older checkout?** Run `git submodule update --init --recursive` at the repository root. Ignore the old top-level `build/cf2.bin` in the app. Use the file in the profile directory above.

## Before using the controller

- **Position feedback.** Tracking a trajectory requires position and velocity estimates. A deckless Crazyflie needs an [external positioning source](https://www.bitcraze.io/documentation/system/positioning/) such as motion capture. Building a deckless profile does not supply those estimates.
- **Controller selection.** PID starts by default. Explicitly selecting TinyMPC starts a stored figure eight. Read [controller selection](apps/controller_tinympc_eigen/README.md#controller-selection) before switching modes.
- **Checks.** With a C++17 host compiler, run `make test` with the same profile, for example `make test PROFILE=brushed`. The [controller guide](apps/controller_tinympc_eigen/README.md#host-checks) explains test coverage, parameter generation and troubleshooting.

## Research history

This integration builds on the [A²R Lab research sandbox at cd418ff](https://github.com/A2R-Lab/tinympc-crazyflie/tree/cd418ffe4254dd963cd1272701447a9d112929d6). The [Robotic Exploration Lab firmware](https://github.com/RoboticExplorationLab/tinympc-crazyflie-firmware) contains the original Crazyflie experiments from [TinyMPC at ICRA 2024](https://arxiv.org/abs/2310.16985).
