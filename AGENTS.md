# TinyMPC on Crazyflie

## Hardware boundary

Use the host checks below for routine development. The app's `test.py` commands a real takeoff, and `make cload` flashes a device. Only run these when the user explicitly requests the corresponding hardware operation. Report builds, host checks and flight tests separately.

## Where to edit

- Work in [apps/controller_tinympc_eigen](apps/controller_tinympc_eigen/). The controller lives in `src/controller_tinympc.cpp`. The on-board solver lives in `TinyMPC-ADMM/src/tinympc/`.
- The root `TinyMPC/` submodule supplies parameter generation. The `crazyflie-firmware/` submodule supplies stock Bitcraze firmware. Keep integration changes in the app. Review submodule pointer changes explicitly when updating dependencies.
- Generate `src/tinympc_generated_params.h` with `python3 tools/tinympc_to_crazyflie_adapter.py` from the app directory. Choose the intended hardware and solver settings at the prompts. Review the diff and include the regenerated header with model changes. See [parameter generation](apps/controller_tinympc_eigen/README.md#parameter-generation) for prerequisites.

## Verification

From the repository root, initialize submodules on a fresh clone with `git submodule update --init --recursive`. For controller or firmware changes, run the following from the root.

```sh
cd apps/controller_tinympc_eigen
python3 tests/test_local_frame.py
python3 tests/test_firmware.py
make
```

- The host tests extract production functions by name. Update the extraction markers if you rename or move a tested function. Keep the assertions for frame transforms, PID startup, explicit TinyMPC selection and disabled motor output.
- If AddressSanitizer fails during initialization, rerun with `SANITIZERS=undefined` and report the reduced coverage.
- Check the build's flash, RAM and core-coupled memory (CCM) totals. CCM has little headroom. Report any increase when changing the solver, horizon or task stacks.
- When changing controller selection or the compile-time `en_traj` default, update the [controller guide](apps/controller_tinympc_eigen/README.md#controller-selection) and [root README](README.md) together.
