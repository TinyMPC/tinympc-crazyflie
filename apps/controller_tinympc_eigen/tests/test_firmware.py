#!/usr/bin/env python3
"""Check the TinyMPC handoff and motor mapping against the pinned Bitcraze code."""
import os
from pathlib import Path
import subprocess
import tempfile

from test_local_frame import definition, profile_directory


def main():
    app = Path(__file__).resolve().parents[1]
    fw = app.parents[1] / "crazyflie-firmware/src"
    source = (app / "src/controller_tinympc.cpp").read_text()
    controller = (fw / "modules/src/controller/controller.c").read_text()
    motors = (fw / "modules/src/power_distribution_quadrotor.c").read_text()
    driver = (fw / "drivers/src/motors.c").read_text()
    profile = profile_directory(app)
    functions = [
        definition(controller, "void controllerInit("),
        definition(source, "void controllerOutOfTreeInit("),
        definition(source, "static void setMotorCommands("),
        definition(motors, "static void powerDistributionForce("),
        definition(motors, "void powerDistribution("),
        "#include <bitcraze_driver.h>",
    ]
    with tempfile.TemporaryDirectory(prefix="tinympc-firmware-") as directory:
        temp = Path(directory)
        # The stock driver leaves two parameters unused in pass-through mode.
        # Compile it as an upstream header, like the platform defaults.
        (temp / "bitcraze_driver.h").write_text(
            definition(driver, "float motorsCompensateBatteryVoltage(") + "\n")
        mode = ("#define TINYMPC_A2R_MOTOR_COMMANDS 1" if profile.name == "brushless-lab"
                else "#define CONFIG_ENABLE_THRUST_BAT_COMPENSATED 1")
        (temp / "autoconf.h").write_text(mode + """

#if TINYMPC_GENERATED_IS_BRUSHLESS
#define CONFIG_PLATFORM_CF21BL 1
#ifdef CONFIG_ENABLE_THRUST_BAT_COMPENSATED
#define CONFIG_THRUST_BAT_COMPENSATION_MAX_THRUST 200
#endif
#else
#define CONFIG_PLATFORM_CF2 1
#define CONFIG_CRAZYFLIE_LEGACY_PROPELLERS 1
#endif
""")
        # Keep the controller and the tests under the normal warning policy.
        local = temp / "local"
        local.mkdir()
        (local / "production_firmware.h").write_text("\n\n".join(functions))
        binary = temp / "test_firmware"
        subprocess.run([
            os.environ.get("CXX", "c++"), "-std=c++17", "-O1", "-g",
            "-Wall", "-Wextra", "-Werror", "-DCONFIG_CONTROLLER_OOT=1",
            "-fsanitize=" + os.environ.get("SANITIZERS", "address,undefined"),
            "-isystem", str(app / "TinyMPC-ADMM/ext/Eigen"),
            "-isystem", str(fw / "modules/interface"),
            "-isystem", str(fw / "modules/interface/controller"),
            "-isystem", str(fw / "hal/interface"),
            "-isystem", str(fw / "platform/interface"),
            "-isystem", str(fw / "utils/interface/lighthouse"),
            "-I", str(local), "-I", str(profile), "-I", str(app / "src"), "-isystem", str(temp),
            str(app / "tests/test_firmware.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
