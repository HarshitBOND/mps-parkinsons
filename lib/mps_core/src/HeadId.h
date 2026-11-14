// Detachable-head identification by a resistor inside the head.
//
// Circuit (handle side): 3V3 --[10k pull-up]--+-- ADC1 pin
//                                             |
// Head side:                                 [R_id] -- GND
//   V = 3.3 * R_id / (R_id + 10k)  ->  R_id = 10k * V / (3.3 - V)
//
// Why kOhm and not the 0.2 Ohm .. 30 Ohm first proposed: header/pogo contact
// resistance is 10-100 mOhm and drifts with wear, water and food, and the ESP32 ADC
// cannot resolve milliohms. kOhm values put the reading in the middle of the ADC range.
//
// Known heads use E24 values with >= 12 % spacing (bins). Any other resistor still works:
// it is treated as a GENERIC head whose mass follows the linear rule mass = 5 g per kOhm
// (the original "linear mapping" idea, just scaled to kOhm).
#pragma once
#include <cstdint>

#include "Math3D.h"

namespace mps {

enum class HeadType : uint8_t {
  None = 0,  // open circuit: no head attached -> motors off
  Shorted,   // ~0 Ohm: wet/shorted contacts -> fault
  Spoon, Fork, SoupSpoon, Comb, Toothbrush, Cup, Pen, Makeup, TestRig,
  Generic,   // unknown resistor -> linear mass rule
};

struct HeadParams {
  HeadType type = HeadType::None;
  const char* name = "none";
  float r_nominal_ohm = 0;
  float mass_kg = 0;           // head + typical payload (food, liquid)
  float com_m = 0;             // centre of mass distance from the last joint axis
  float voltage_limit = 0;     // SimpleFOC motor.voltage_limit (V)
  float cancel_gain = 0;       // 0..1 fraction of detected tremor that is cancelled
  float joint_limit_rad = 0;   // max travel around the posed home angle
  bool level_hold = false;     // keep the head level to gravity (cups, soup spoon)
  Vec3 default_pose_rad;       // joint angles if the user never posed this head
  bool overweight = false;     // static torque exceeds what the motors can give
};

struct MotorSpec {
  // 2805 140KV gimbal motor estimates. MEASURE phase resistance on the real motors.
  float kv_rpm_per_v = 140.0f;
  float phase_res_ohm = 10.0f;
  float torque_const() const { return 60.0f / (2 * kPi * kv_rpm_per_v); }  // ~0.068 Nm/A
  float max_torque(float voltage_limit) const { return torque_const() * voltage_limit / phase_res_ohm; }
};

class HeadId {
 public:
  static constexpr float kVref = 3.3f;
  static constexpr float kPullup = 10000.0f;
  static constexpr float kGenericGramsPerKohm = 5.0f;
  // Open socket. The ESP32-S3 ADC saturates at ~3.1 V (12 dB attenuation), so an open input reads
  // 3.05-3.1 V and noise can dip below a 3.10 V threshold: it then looked like a ~150 kOhm generic
  // head and powered the motors. 2.95 V (= 84 kOhm) leaves margin; the 47k test rig reads 2.72 V
  // (2.77 V at +12 %), so every table head still fits below it.
  static constexpr float kOpenVolts = 2.95f;

  // Volts at the ADC pin -> resistance (Ohm). Returns <0 for open circuit.
  static float voltsToOhms(float v);
  // Full classification.
  static HeadParams classify(float volts, const MotorSpec& motor = MotorSpec{});
  static HeadParams fromType(HeadType t, const MotorSpec& motor = MotorSpec{});
  // Expected ADC volts for a resistor (used by tests and the /head-add skill).
  static float ohmsToVolts(float r) { return kVref * r / (r + kPullup); }

  static const HeadParams* table(int& count);

  // Sets p.overweight: static holding torque (mass * g * CoM offset) must stay below 60 % of what
  // the motor can give at p.voltage_limit; the other 40 % is kept for the tremor torque.
  static void checkTorque(HeadParams& p, const MotorSpec& motor = MotorSpec{});
  // True if a and b are the same head. Known heads match by type; two GENERIC heads match only
  // if their resistors agree within the classification tolerance (so a swap is noticed).
  static bool sameHead(const HeadParams& a, const HeadParams& b);
};

// Debounces head changes: the classification must be stable for N consecutive ADC samples.
// Call update() once per NEW ADC sample, not once per control tick, or the debounce time
// collapses (the firmware reads the head ADC at 100 Hz but ticks at 1 kHz).
class HeadDetector {
 public:
  explicit HeadDetector(int stable_reads = 8) : need_(stable_reads) {}  // 8 samples = 80 ms at 100 Hz
  // Returns true when the confirmed head changed.
  bool update(float volts);
  const HeadParams& current() const { return current_; }

 private:
  int need_;
  int count_ = 0;
  HeadParams candidate_;
  HeadParams current_;
};

}  // namespace mps
