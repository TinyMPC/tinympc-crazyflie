#include <Eigen/Dense>
#include <cassert>
#include <cstdio>
#include <cstring>
#include "controller.h"
#include "tinympc_generated_params.h"
#include "platform_defaults.h"

#define ASSERT assert
#ifdef CONFIG_ENABLE_THRUST_BAT_COMPENSATED
constexpr int NBR_OF_MOTORS = STABILIZER_NR_OF_MOTORS;
#endif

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

  // Check the real selected header, including the precomputed hover offset
  // and both directions of the motor model used by the stored reference.
  const float hover = TINYMPC_GENERATED_MASS_MG * 1e-6f * 9.81f / NINPUTS;
  for (int motor = 0; motor < NINPUTS; ++motor) {
    assert(fabsf(tinympc_generated_physical_hover_thrust[motor] - hover) < 1e-6f);
  }
  const float hoverCommand = tinympc_generated_thrust_to_normalized_command(hover);
  assert(hoverCommand > 0 && hoverCommand < 1);
  assert(fabsf(tinympc_generated_normalized_command_to_thrust(hoverCommand) - hover) < 1e-6f);
  for (int i = 1; i <= 100; ++i) {
    const float u = i / 100.0f;
    const float thrust = tinympc_generated_normalized_command_to_thrust(u);
    assert(fabsf(tinympc_generated_thrust_to_normalized_command(thrust) - u) < 1e-5f);
  }

  control_t control{};
  setpoint_t setpoint{};
  motors_thrust_uncapped_t motors{};
  setpoint.mode.z = modeAbs;
#ifdef TINYMPC_A2R_MOTOR_COMMANDS
  // Golden 16-bit commands from A2R cd418ff and its de14ff9f brushless driver.
  // Include both sides of hover. A compensated mapping also matches hover at 3.7 V.
  assert(fabsf(tinympc_generated_input_upper[0] - 0.2024895f) < 1e-6f);
  ZU_new[0] << -0.03f, 0.0f, 0.03f, 0.25f;
  setMotorCommands(&control, &setpoint);
  powerDistribution(&control, &motors);
  const int expected[] = {33214, 38923, 43896, 65535};
  for (float voltage : {3.5f, 3.7f, 4.2f}) {
    for (int i = 0; i < NINPUTS; ++i) {
      assert(motorsCompensateBatteryVoltage(i, motors.list[i], voltage) == expected[i]);
    }
  }
#else
  // Pass hover through the pinned motor driver, then evaluate the board's
  // forward voltage-to-thrust curve. This catches double PWM conversion.
  ZU_new[0].setZero();
  setMotorCommands(&control, &setpoint);
  powerDistribution(&control, &motors);
  for (float voltage : {3.7f, 4.2f}) {
    for (int i = 0; i < NINPUTS; ++i) {
      const float pwm = motorsCompensateBatteryVoltage(i, motors.list[i], voltage);
      assert(pwm > 0 && pwm < UINT16_MAX);
      const float v = pwm / UINT16_MAX * voltage;
      const float force = VMOTOR2THRUST0 + v * (VMOTOR2THRUST1 +
                          v * (VMOTOR2THRUST2 + v * VMOTOR2THRUST3));
      assert(fabsf(force - hover) < 1e-5f);
    }
  }
#endif
  // Include both saturation limits and exercise each motor independently.
  for (int sample = 0; sample <= 1024; ++sample) {
    for (int i = 0; i < NINPUTS; ++i) {
      ZU_new[0](i) = ((sample + 131 * i) % 1025 - 512) / 1024.0f;
    }
    setMotorCommands(&control, &setpoint);
    assert(control.controlMode == controlModeForce);
    powerDistribution(&control, &motors);
    for (int i = 0; i < NINPUTS; ++i) {
      const float command = control.normalizedForces[i];
      assert(command >= 0 && command <= 1);
      assert(motors.list[i] == static_cast<uint16_t>(command * UINT16_MAX));
#ifdef TINYMPC_A2R_MOTOR_COMMANDS
      const float thrust = ZU_new[0](i) + tinympc_generated_physical_hover_thrust[i];
      const float ratio = thrust <= 0.0f ? 0.0f : fminf(1.0f, sqrtf(thrust / 3.72e-8f) / 2900.0f);
      assert(motors.list[i] == static_cast<uint16_t>(ratio * UINT16_MAX));
#else
      const float requested = fmaxf(0, fminf(hover + ZU_new[0](i), THRUST_MAX));
      const float dispatched = motors.list[i] * THRUST_MAX / UINT16_MAX;
      assert(fabsf(dispatched - requested) < 4e-6f);
#endif
    }
  }
  ZU_new[0].setConstant(0.1f);
  setpoint.mode.z = modeDisable;
  setMotorCommands(&control, &setpoint);
  powerDistribution(&control, &motors);
  for (auto value : motors.list) assert(value == 0);
  std::puts("PASS: PID startup, controller switching, motor driver at hover, per-motor scaling and disabled output");
}
