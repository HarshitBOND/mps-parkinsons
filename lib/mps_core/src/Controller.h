// Top-level device logic: state machine + all core blocks. Hardware-independent:
// firmware (src/main.cpp) and the simulator (sim/sim_main.cpp) both drive this class.
//
// Buttons:  A short = start / stop stabilising (also "confirm" in POSE)
//           A long  = POSE mode (motors go limp, bend the head by hand, then press A)
//           B long  = re-run tremor calibration
//           B short = show battery level on the LED
#pragma once
#include "Button.h"
#include "HeadId.h"
#include "OrientationFilter.h"
#include "Stabilizer.h"
#include "Storage.h"
#include "TremorCalibrator.h"

namespace mps {

enum class State : uint8_t {
  Boot, CalibrateSensors, NoHead, MoveToPose, Idle, Pose, CalibrateTremor, Stabilize, LowBattery, Fault,
  HardwareFault  // IMU / motor / encoder failed: motors off until reboot
};
const char* stateName(State s);

enum class MotorMode : uint8_t { Off, Free, Position };

enum class Led : uint8_t {
  Off, Boot, NoHead, Idle, Pose, Calibrating, Stabilizing, Battery, Error, LowBattery,
  HardwareFault  // red double-flash: different from the plain red blink of a shorted head
};

struct Inputs {
  float dt = 0.001f;
  Vec3 gyro;          // rad/s, handle frame, raw (bias removed inside)
  Vec3 accel;         // m/s^2, handle frame
  Vec3 q_meas;        // joint angles (rad), already zero-referenced
  float head_volts = 3.3f;
  bool head_fresh = true;  // true only on ticks that carry a NEW head ADC sample (debounce counts samples)
  float vbat = 11.1f;
  bool btn_a = false, btn_b = false;
  bool imu_ok = true;  // false when the IMU read returned a dead-bus frame (all 0x00 / 0xFF)
  bool hw_ok = true;   // false when the HAL found a failed part at boot (IMU, motor, encoder)
};

struct Outputs {
  MotorMode motor_mode = MotorMode::Off;
  Vec3 q_cmd;
  float voltage_limit = 0;
  Led led = Led::Off;
  float led_level = 0;   // progress / battery 0..1
  int haptic_pulses = 0; // >0: HAL should buzz the motors this many short times (then clears)
  // True when the HAL may drive the motors for the buzz even though motor_mode is Off/Free
  // (head removed, POSE). False in BOOT, FAULT and LOW_BATTERY: there the motors must stay off
  // and the pulses are dropped.
  bool haptic_ok = false;
};

struct ControllerConfig {
  float fs_hz = 1000.0f;
  float sensor_cal_s = 2.0f;
  float tremor_cal_s = 25.0f;
  float pose_slew_rad_s = 90.0f * kDeg;
  float vbat_low = 9.6f;   // 3.2 V/cell: warn and stop
  float vbat_ok = 10.2f;   // hysteresis to leave LowBattery
  float error_show_s = 3.0f;
  float imu_dead_s = 0.5f;  // IMU silent (bad frames or |accel| < 0.2 g) this long -> HARDWARE_FAULT
  StabilizerConfig stab;
};

class Controller {
 public:
  Controller(Storage& storage, const ControllerConfig& cfg = ControllerConfig{});
  Outputs step(const Inputs& in);

  State state() const { return state_; }
  const HeadParams& head() const { return heads_.current(); }
  const TremorProfile& profile() const { return profile_; }
  const Vec3& qHome() const { return q_home_; }
  const Vec3& gyroBias() const { return bias_; }
  const Stabilizer& stabilizer() const { return stab_; }
  const TremorCalibrator& calibrator() const { return cal_; }
  OrientationFilter& orientation() { return ori_; }

 private:
  void enter(State s);
  void startStabilize(const Vec3& up);
  void attachHead(const HeadParams& head, const Vec3& q_meas);
  Vec3 slewTo(const Vec3& target, float dt);

  Storage& storage_;
  ControllerConfig cfg_;
  State state_ = State::Boot;
  float t_state_ = 0;
  Button a_, b_;
  HeadDetector heads_;
  OrientationFilter ori_;
  TremorCalibrator cal_;
  Stabilizer stab_;
  TremorProfile profile_;
  Vec3 bias_, bias_acc_, q_home_, q_cmd_;
  long bias_n_ = 0;
  float low_batt_t_ = 0;
  float error_t_ = 0;
  float battery_show_t_ = 0;
  float imu_bad_t_ = 0;
  Vec3 last_accel_{0, 0, 9.81f};
  int pending_haptic_ = 0;
};

}  // namespace mps
