#include <Eigen/Dense>
#include <cassert>
#include <cstdio>
#include <cstring>
#include "controller.h"
#include "tinympc_generated_params.h"

constexpr int NINPUTS = TINYMPC_GENERATED_INPUT_DIM;
static Eigen::Vector4f ZU_new[1];

// Replace hardware services and count controller activations. The selection
// logic, output conversion and Bitcraze power distribution run unmodified.
static ControllerType currentController = ControllerTypeAutoSelect;
static ControllerType requestedController = ControllerTypeAutoSelect;
static bool parameterAvailable = true;
static int mpcStarts = 0;
static int pidStarts = 0;
#define DEBUG_PRINT(...) ((void)0)
using paramVarId_t = int;
#define PARAM_VARID_IS_VALID(id) ((id) >= 0)
static paramVarId_t paramGetVarId(const char* group, const char* name) {
  assert(!std::strcmp(group, "stabilizer") && !std::strcmp(name, "controller"));
  return parameterAvailable ? 0 : -1;
}
static int paramGetInt(paramVarId_t id) {
  assert(PARAM_VARID_IS_VALID(id));
  return requestedController;
}
static void initTinyMpc() { ++mpcStarts; }
static void initController() {
  if (currentController == ControllerTypeOot) controllerOutOfTreeInit();
  else if (currentController == ControllerTypePID) ++pidStarts;
  else assert(false);
}
static void powerDistributionLegacy(const control_t*, motors_thrust_uncapped_t*) {
  assert(false);
}
static void powerDistributionForceTorque(const control_t*, motors_thrust_uncapped_t*) {
  assert(false);
}
#include "production_firmware.h"

static void selectController(ControllerType requested, ControllerType expected) {
  requestedController = requested;
  controllerInit(requested);
  assert(currentController == expected);
}

int main() {
  static_assert(ControllerTypePID == 1 && ControllerTypeOot == 6);
  selectController(ControllerTypeAutoSelect, ControllerTypePID);
  assert(pidStarts == 1 && mpcStarts == 0);
  selectController(ControllerTypeOot, ControllerTypeOot);
  selectController(ControllerTypePID, ControllerTypePID);
  selectController(ControllerTypeOot, ControllerTypeOot);
  selectController(ControllerTypeAutoSelect, ControllerTypePID);
  parameterAvailable = false;
  selectController(ControllerTypeOot, ControllerTypePID);
  assert(pidStarts == 4 && mpcStarts == 2);

  control_t control{};
  setpoint_t setpoint{};
  motors_thrust_uncapped_t motors{};
  setpoint.mode.z = modeAbs;
  // Include both saturation limits and exercise each motor independently.
  for (int sample = 0; sample <= 1024; ++sample) {
    for (int i = 0; i < NINPUTS; ++i) {
      ZU_new[0](i) = ((sample + 131 * i) % 1025 - 512) / 1024.0f;
    }
    setMotorCommands(&control, &setpoint);
    assert(control.controlMode == controlModeForce);
    powerDistribution(&control, &motors);
    for (int i = 0; i < NINPUTS; ++i) {
      const float command = tinympc_generated_thrust_to_normalized_command(
          ZU_new[0](i) + tinympc_generated_physical_hover_thrust[i]);
      assert(command >= 0 && command <= 1);
      // The A2R controller's previous PWM conversion truncated to uint16_t.
      assert(motors.list[i] == static_cast<uint16_t>(command * UINT16_MAX));
    }
  }
  ZU_new[0].setConstant(0.1f);
  setpoint.mode.z = modeDisable;
  setMotorCommands(&control, &setpoint);
  powerDistribution(&control, &motors);
  for (auto value : motors.list) assert(value == 0);
  std::puts("PASS: PID startup, controller switching, per-motor scaling and disabled output");
}
