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

### Motor output

TinyMPC computes a thrust request per motor. The profile determines how it reaches the [Bitcraze motor driver](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/drivers/src/motors.c#L180-L221).

| Profile | Motor command | Battery compensation |
| --- | --- | --- |
| `brushless-lab` | Original [A²R motor ratio](https://github.com/A2R-Lab/tinympc-crazyflie/blob/cd418ffe4254dd963cd1272701447a9d112929d6/apps/controller_tinympc_eigen/src/controller_tinympc.cpp#L434-L454) and solver input bounds | Off for every controller in this build, including PID |
| `brushed`, `brushless`, `custom` | Fraction of the board's maximum thrust, limited to the board's range | On |

Both paths use Bitcraze's [power distribution](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c) to scale the command to 16 bits. A²R's brushless driver passed that ratio through unchanged. Enabling [battery compensation](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/battery_compensation/) would reinterpret the ratio as a thrust request. The build checks the pairing automatically.

For the lab profile, a fixed thrust request gives the same motor command as the battery discharges. Actual thrust can still change with voltage. Matching the A²R commands does not establish identical flight performance on the new firmware.

The stored figure eight uses the original motor model to convert its reference commands to thrust offsets. The controller adds the solver's output to the modeled hover thrust before sending each motor request.

## Parameter generation

Each [profile](profiles/) contains a `tinympc_generated_params.h` with the linear model, motor conversion, costs, constraints and solver cache. Standard builds use these headers directly with the fixed-size solver in `TinyMPC-ADMM`. Regeneration uses a C++ bridge to [upstream TinyMPC](https://github.com/TinyMPC/TinyMPC). The common settings are 25 horizon knots, 20 ms between prediction knots, 100 Hz solves and two ADMM iterations.

### Hardware assumptions

- [Crazyflie 2.1](https://www.bitcraze.io/products/old-products/crazyflie-2-1/) uses the brushed `cf2` target and a nominal takeoff mass of 29 g. The profile selects the original propeller curve. The 2.1+ and upgraded propeller kits use a different curve. The model uses the existing Förster estimates for inertia and motor response.
- [Crazyflie 2.1 Brushless](https://www.bitcraze.io/products/crazyflie-2-1-brushless/) uses `cf21bl`. The nominal mass is 34 g with legs and 37 g with guards. The model approximates the 3 g difference as four equal masses at the motors. Stock inertias are estimates derived from the lab model.
- `brushless-lab` preserves the 45 g reference and inertia from the [nano-drone benchmark, section 4.1](https://arxiv.org/abs/2512.14450). The reference includes both decks. The preset retains the original guard setting. The reference mass already includes the payload.

Check the takeoff mass with the battery and accessories installed. The nominal values are starting points. A successful build cannot establish that a model is accurate for your vehicle.

### Custom parameters

For a setup outside the table, run the generator from the app directory. You need the pinned `TinyMPC` submodule, a C++17 compiler and Python 3.10 or later. The following environment matches CI.

```sh
python3.11 -m venv .venv
. .venv/bin/activate
python3 -m pip install numpy==1.26.4 autograd==1.7.0
python3 tools/tinympc_to_crazyflie_adapter.py
```

Choose the motor type and decks. On brushless hardware also select legs or guards. Press Enter at the solver prompts to keep the standard settings. For example, for a brushless vehicle with guards and no decks, choose **Brushless**, **None**, **Attached**. Confirm that the summary reports **37 g**.

```sh
make test PROFILE=custom
make PROFILE=custom
```

The generator writes `profiles/custom/tinympc_generated_params.h` locally. Rerunning it replaces only the custom header. The binary goes to `build/custom-cf2/cf2.bin` or `build/custom-cf21bl/cf21bl.bin`.

The custom model adds 4.4 g for the [AI-deck 1.1](https://www.bitcraze.io/products/ai-deck/) and 1.6 g for the [Flow deck v2](https://www.bitcraze.io/products/flow-deck-v2/). With guards and both decks this gives **43 g**. Select `brushless-lab` directly to reproduce the **45 g** research configuration.

### Updating a preset

After changing the model or solver settings in [the generator](tools/tinympc_to_crazyflie_adapter.py), regenerate the affected profile explicitly. For example, to update the stock brushless preset, run the following in the Python environment above.

```sh
python3 tools/tinympc_to_crazyflie_adapter.py --profile brushless
git diff -- profiles/brushless
python3 tests/test_profiles.py -v
make test PROFILE=brushless
make PROFILE=brushless
```

Review the generated header and include it with the model change. The model tests regenerate all three presets in memory, compare the cache and check the linearized hover dynamics.

## Host checks

```sh
make test PROFILE=brushed
make test PROFILE=brushless
make test PROFILE=brushless-lab
```

These tests compile selected production functions with a host C++17 compiler and use no radio. They check coordinate transforms, PID startup, controller switching, motor saturation and disabled output. For the lab profile, the tests compare the driver output at 3.5 V, 3.7 V and 4.2 V against A²R commands below, at and above hover. For compensated profiles, they verify the modeled hover thrust at 3.7 V and 4.2 V.

The tests enable AddressSanitizer and UndefinedBehaviorSanitizer by default. If AddressSanitizer fails during startup, run with UndefinedBehaviorSanitizer alone, for example `SANITIZERS=undefined make test PROFILE=brushed`.

[Crazyflie CI](../../.github/workflows/ci.yml) runs the host checks and builds each firmware profile. It checks the selected board, mass and controller, then reports flash, RAM and core-coupled memory (CCM) usage. Check CCM after any change to the horizon or task stacks. The brushed build has little headroom.

**The separate `test.py` script sends real flight commands.** The host tests do not verify radio timing, controller handoff in flight, or landing.

## Troubleshooting

| Symptom | Action |
| --- | --- |
| Missing firmware or TinyMPC files | Run `git submodule update --init --recursive` at the repository root. |
| Missing custom header | Run the interactive generator before `make PROFILE=custom`. |
| Unexpected board or mass in `.config` | Check your profile. Run `make clean PROFILE=brushless` and `make PROFILE=brushless` with the same profile name. |
| A previous build left a different binary | Use the path in the final build message. Keep the same explicit `PROFILE` for any `cload` invocation. |
