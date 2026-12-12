#!/usr/bin/env python3
"""Check the TinyMPC handoff and motor mapping against the pinned Bitcraze code."""
import os
from pathlib import Path
import subprocess
import tempfile

from test_local_frame import definition


def main():
    app = Path(__file__).resolve().parents[1]
    fw = app.parents[1] / "crazyflie-firmware/src"
    source = (app / "src/controller_tinympc.cpp").read_text()
    controller = (fw / "modules/src/controller/controller.c").read_text()
    motors = (fw / "modules/src/power_distribution_quadrotor.c").read_text()
    functions = [
        definition(controller, "void controllerInit("),
        definition(source, "void controllerOutOfTreeInit("),
        definition(source, "static void setMotorCommands("),
        definition(motors, "static void powerDistributionForce("),
        definition(motors, "void powerDistribution("),
    ]
    with tempfile.TemporaryDirectory(prefix="tinympc-firmware-") as directory:
        temp = Path(directory)
        (temp / "production_firmware.h").write_text("\n\n".join(functions))
        binary = temp / "test_firmware"
        subprocess.run([
            os.environ.get("CXX", "c++"), "-std=c++17", "-O1", "-g",
            "-Wall", "-Wextra", "-Werror", "-DCONFIG_CONTROLLER_OOT=1",
            "-fsanitize=" + os.environ.get("SANITIZERS", "address,undefined"),
            "-isystem", str(app / "TinyMPC-ADMM/ext/Eigen"),
            "-isystem", str(fw / "modules/interface"),
            "-isystem", str(fw / "modules/interface/controller"),
            "-isystem", str(fw / "hal/interface"),
            "-isystem", str(fw / "utils/interface/lighthouse"),
            "-I", str(app / "src"), "-I", str(temp),
            str(app / "tests/test_firmware.cpp"), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
