#include "HeadId.h"

#include <cmath>

namespace mps {

namespace {

constexpr float kG = 9.81f;
constexpr float kOpenVolts = 3.10f;   // ESP32-S3 ADC saturates ~3.1 V at 12 dB attenuation
constexpr float kShortOhms = 300.0f;
constexpr float kBinTolerance = 1.12f; // +/-12 %: 5 % resistor + 1 % pull-up + ADC error

// name, R, mass, CoM offset, Vlimit, gain, joint limit, level, default pose (q1,q2,q3)
// Masses include payload. com_m is the UNBALANCED offset of the centre of mass from the
// last joint axis after the head's counterweight/shape is designed -- like a camera gimbal,
// heads MUST be balanced: a 2805 gimbal motor gives only ~0.034 Nm at 5 V (SVPWM on 3S).
// Vlimit 5 V keeps working down to a 9 V (empty) pack: SVPWM max = Vbat/sqrt(3).
const HeadParams kTable[] = {
    {HeadType::Spoon,      "spoon",      1000,  0.040f, 0.030f, 5.0f, 0.9f, 25 * kDeg, false, {0, 0, 0}},
    {HeadType::Fork,       "fork",       2200,  0.035f, 0.030f, 5.0f, 0.9f, 25 * kDeg, false, {0, 0, 0}},
    {HeadType::SoupSpoon,  "soup_spoon", 3900,  0.060f, 0.025f, 5.0f, 0.9f, 25 * kDeg, true,  {0, 0, 0}},
    {HeadType::Comb,       "comb",       6800,  0.030f, 0.030f, 4.0f, 0.8f, 30 * kDeg, false, {0, 0, 0}},
    {HeadType::Toothbrush, "toothbrush", 10000, 0.025f, 0.030f, 4.0f, 0.8f, 30 * kDeg, false, {0, 0, 0}},
    // Cup: 90 deg bend on the LAST joint (q3) keeps the middle joint away from gimbal lock.
    // A 300 g cup is NOT possible with these motors; the holder must put the cup's centre of
    // mass within ~2 cm of the axis and total mass (cup + drink) must stay <= ~100 g.
    {HeadType::Cup,        "cup",        15000, 0.100f, 0.020f, 5.0f, 0.9f, 20 * kDeg, true,  {0, 0, 90 * kDeg}},
    {HeadType::Pen,        "pen",        22000, 0.020f, 0.030f, 4.0f, 0.9f, 25 * kDeg, false, {0, 0, 0}},
    {HeadType::Makeup,     "makeup",     33000, 0.020f, 0.030f, 4.0f, 0.9f, 25 * kDeg, false, {0, 0, 0}},
    {HeadType::TestRig,    "test_rig",   47000, 0.050f, 0.020f, 4.0f, 1.0f, 30 * kDeg, false, {0, 0, 0}},
};
constexpr int kTableN = sizeof(kTable) / sizeof(kTable[0]);

}  // namespace

void HeadId::checkTorque(HeadParams& p, const MotorSpec& m) {
  float need = p.mass_kg * kG * p.com_m;
  float have = m.max_torque(p.voltage_limit);
  p.overweight = need > 0.6f * have;  // keep 40 % for the dynamic (tremor) torque
}

bool HeadId::sameHead(const HeadParams& a, const HeadParams& b) {
  if (a.type != b.type) return false;
  if (a.type != HeadType::Generic) return true;
  if (a.r_nominal_ohm <= 0 || b.r_nominal_ohm <= 0) return false;
  float ratio = a.r_nominal_ohm / b.r_nominal_ohm;
  return ratio < kBinTolerance && ratio > 1.0f / kBinTolerance;
}

const HeadParams* HeadId::table(int& count) {
  count = kTableN;
  return kTable;
}

float HeadId::voltsToOhms(float v) {
  if (v >= kOpenVolts) return -1.0f;
  if (v <= 0) return 0.0f;
  return kPullup * v / (kVref - v);
}

HeadParams HeadId::fromType(HeadType t, const MotorSpec& m) {
  for (int i = 0; i < kTableN; ++i)
    if (kTable[i].type == t) {
      HeadParams p = kTable[i];
      checkTorque(p, m);
      return p;
    }
  HeadParams none;
  return none;
}

HeadParams HeadId::classify(float volts, const MotorSpec& m) {
  HeadParams p;
  float r = voltsToOhms(volts);
  if (r < 0) { p.type = HeadType::None; p.name = "none"; return p; }
  if (r < kShortOhms) { p.type = HeadType::Shorted; p.name = "shorted"; return p; }

  for (int i = 0; i < kTableN; ++i) {
    float ratio = r / kTable[i].r_nominal_ohm;
    if (ratio < kBinTolerance && ratio > 1.0f / kBinTolerance) {
      p = kTable[i];
      checkTorque(p, m);
      return p;
    }
  }
  // Generic head: linear mass rule, conservative defaults.
  p.type = HeadType::Generic;
  p.name = "generic";
  p.r_nominal_ohm = r;
  p.mass_kg = (r / 1000.0f) * kGenericGramsPerKohm / 1000.0f;
  p.com_m = 0.03f;
  p.voltage_limit = 5.0f;
  p.joint_limit_rad = 20 * kDeg;
  p.level_hold = false;
  checkTorque(p, m);
  // Heavier generic heads get less aggressive cancellation.
  p.cancel_gain = p.overweight ? 0.4f : 0.8f;
  return p;
}

bool HeadDetector::update(float volts) {
  HeadParams p = HeadId::classify(volts);
  if (!HeadId::sameHead(p, candidate_)) {
    candidate_ = p;
    count_ = 0;
    return false;
  }
  if (count_ < need_) ++count_;
  if (count_ == need_ && !HeadId::sameHead(candidate_, current_)) {
    current_ = candidate_;
    return true;
  }
  return false;
}

}  // namespace mps
