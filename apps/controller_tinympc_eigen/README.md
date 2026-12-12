# Crazyflie controller

Run these commands from `apps/controller_tinympc_eigen`. The [repository README](../../README.md) covers installation and building.

## Controller selection

Bitcraze 2026.08 routes automatic selection to the out-of-tree controller. The app checks the requested `stabilizer.controller` value during initialization and selects PID on automatic selection or when the parameter is unavailable.

| Requested value | Result |
| --- | --- |
| 0 (automatic) or startup | PID |
| 1 | PID |
| 6 | TinyMPC |

With TinyMPC selected, `en_traj = true` in [controller_tinympc.cpp](src/controller_tinympc.cpp) plays the stored figure eight. Set it to `false` and rebuild to use commander setpoints. Changing controller mode resets the reference when TinyMPC initializes.

The adapter converts each motor's requested thrust to a normalized command. The [Bitcraze power distribution implementation](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c) accepts these commands through `controlModeForce`. It clips each channel to the unit interval and scales it to 16 bits. Earlier firmware revisions may declare this mode without implementing it. Keep the firmware submodule pinned when reproducing this build.

## Parameter generation

The checked-in [header](src/tinympc_generated_params.h) contains the model, costs, bounds and precomputed solver data. The firmware compiles the fixed-size solver in `TinyMPC-ADMM`. Regeneration uses the [upstream TinyMPC](https://github.com/TinyMPC/TinyMPC) submodule through a C++ bridge.

To regenerate, use Python 3.10 or later with NumPy and Autograd, plus a host C++17 compiler.

```sh
python3 tools/tinympc_to_crazyflie_adapter.py
make
```

The defaults match the checked-in configuration. They select the brushless model, both decks, propeller guards, 25 horizon knots, a 20 ms prediction step, a 100 Hz solve rate and two ADMM iterations. Review memory usage after each build. The 2026.08 build with Arm GNU 13.3 used 64,984 of 65,536 bytes of core-coupled memory (CCM).

## Host checks

These tests compile selected production functions with a host C++17 compiler and use no radio.

```sh
python3 tests/test_local_frame.py
python3 tests/test_firmware.py
```

The first test checks coordinate transforms. The second combines the controller's initialization and output functions with Bitcraze's selection and motor distribution logic. It replaces hardware services with test doubles. Both tests enable AddressSanitizer and UndefinedBehaviorSanitizer by default. On systems where AddressSanitizer cannot initialize, set `SANITIZERS=undefined` to run with UndefinedBehaviorSanitizer alone.

**Hardware validation is pending.** The separate `test.py` script sends real flight commands. The host tests do not verify radio timing, controller handoff in flight, or landing.
