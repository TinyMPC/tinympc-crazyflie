# TinyMPC on Crazyflie

Run TinyMPC as an out-of-tree controller on [Bitcraze Crazyflie firmware 2026.08](https://github.com/bitcraze/crazyflie-firmware/releases/tag/2026.08). The controller uses the upstream firmware directly. All integration code lives in [the controller app](apps/controller_tinympc_eigen/).

**Migration status** — The firmware builds and the host tests pass. Hardware validation of the new firmware is pending. The supplied parameters target a Crazyflie 2.1 Brushless with an AI-deck, Flow deck and propeller guards.

## Build

Install Git, GNU Make, Python 3 and the Arm GNU embedded C/C++ toolchain. On macOS, install GNU coreutils and GNU sed through Homebrew.

```sh
git clone --recursive https://github.com/TinyMPC/tinympc-crazyflie.git
cd tinympc-crazyflie/apps/controller_tinympc_eigen
make
```

The build produces `build/cf2.bin`. PID is the startup controller. Selecting TinyMPC explicitly starts the stored figure-eight reference by default. See [configuration and tests](apps/controller_tinympc_eigen/README.md) for controller modes and parameter generation.

## Research history

This integration builds on the [A²R Lab research sandbox at cd418ff](https://github.com/A2R-Lab/tinympc-crazyflie/tree/cd418ffe4254dd963cd1272701447a9d112929d6). The [Robotic Exploration Lab firmware](https://github.com/RoboticExplorationLab/tinympc-crazyflie-firmware) contains the original Crazyflie experiments from [TinyMPC at ICRA 2024](https://arxiv.org/abs/2310.16985).
