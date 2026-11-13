#include "Controller.h"

namespace mps {

const char* stateName(State s) {
  switch (s) {
    case State::Boot: return "BOOT";
    case State::CalibrateSensors: return "CAL_SENSORS";
    case State::NoHead: return "NO_HEAD";
    case State::MoveToPose: return "MOVE_TO_POSE";
    case State::Idle: return "IDLE";
    case State::Pose: return "POSE";
    case State::CalibrateTremor: return "CAL_TREMOR";
    case State::Stabilize: return "STABILIZE";
    case State::LowBattery: return "LOW_BATTERY";
    case State::Fault: return "FAULT";
  }
  return "?";
}

Controller::Controller(Storage& storage, const ControllerConfig& cfg)
    : storage_(storage), cfg_(cfg) {
  ori_.setGains(1.0f, 0.0f);
  if (!storage_.loadProfile(profile_)) profile_ = TremorProfile::defaults();
}

void Controller::enter(State s) {
  state_ = s;
  t_state_ = 0;
  pending_haptic_ += 1;  // every state change is felt in the hand, not only seen on the LED
}

Vec3 Controller::slewTo(const Vec3& target, float dt) {
  float step = cfg_.pose_slew_rad_s * dt;
  Vec3 q = q_cmd_;
  for (int i = 0; i < 3; ++i) q[i] += clampf(target[i] - q[i], -step, step);
  return q;
}

void Controller::startStabilize(const Vec3& up) {
  stab_.configure(cfg_.fs_hz, profile_, heads_.current(), cfg_.stab);
  stab_.start(q_home_, up);
  enter(State::Stabilize);
}

Outputs Controller::step(const Inputs& in) {
  const float dt = in.dt;
  t_state_ += dt;
  Outputs out;

  Vec3 gyro = in.gyro - bias_;
  ori_.update(gyro, in.accel, dt);
  Vec3 up = ori_.upInBody();

  Button::Event ea = a_.update(in.btn_a, dt);
  Button::Event eb = b_.update(in.btn_b, dt);
  bool head_changed = in.head_fresh ? heads_.update(in.head_volts) : false;
  const HeadParams& head = heads_.current();

  // ---- global guards -------------------------------------------------------
  if (state_ != State::Boot && state_ != State::CalibrateSensors && state_ != State::Fault) {
    if (in.vbat < cfg_.vbat_low) low_batt_t_ += dt; else low_batt_t_ = 0;
    if (low_batt_t_ > 2.0f && state_ != State::LowBattery) enter(State::LowBattery);
    if (head_changed && state_ != State::LowBattery) {
      if (head.type == HeadType::Shorted) enter(State::Fault);
      else if (head.type == HeadType::None) enter(State::NoHead);
      else {
        if (!storage_.loadPose(head.type, q_home_)) q_home_ = head.default_pose_rad;
        q_cmd_ = in.q_meas;
        enter(State::MoveToPose);
      }
    }
  }

  switch (state_) {
    case State::Boot:
      bias_acc_ = Vec3{}; bias_n_ = 0;
      enter(State::CalibrateSensors);
      break;

    case State::CalibrateSensors:
      // Gyro bias = mean rate. Tremor is zero-mean, so this works even in a shaking hand,
      // but it is best done with the device lying on the table at power-on.
      bias_acc_ = bias_acc_ + in.gyro; bias_n_++;
      if (t_state_ >= cfg_.sensor_cal_s) {
        bias_ = bias_acc_ * (1.0f / float(bias_n_));
        if (bias_.norm() > 5.0f * kDeg) { bias_ = Vec3{}; error_t_ = cfg_.error_show_s; }
        ori_.reset();
        enter(State::NoHead);  // head detector decides from here (head_changed fires)
        // If the head was already stable during calibration, act on it now.
        if (head.type == HeadType::Shorted) enter(State::Fault);
        else if (head.type != HeadType::None) {
          if (!storage_.loadPose(head.type, q_home_)) q_home_ = head.default_pose_rad;
          q_cmd_ = in.q_meas;
          enter(State::MoveToPose);
        }
      }
      break;

    case State::NoHead:
      q_cmd_ = in.q_meas;
      break;

    case State::MoveToPose: {
      q_cmd_ = slewTo(q_home_, dt);
      Vec3 d = q_cmd_ - q_home_;
      if (d.norm() < 0.5f * kDeg) enter(State::Idle);
      break;
    }

    case State::Idle:
      q_cmd_ = q_home_;
      if (ea == Button::Event::Short) {
        if (profile_.valid) startStabilize(up);
        else { cal_.start(cfg_.fs_hz, cfg_.tremor_cal_s); enter(State::CalibrateTremor); }
      } else if (ea == Button::Event::Long) {
        enter(State::Pose);
      } else if (eb == Button::Event::Long) {
        cal_.start(cfg_.fs_hz, cfg_.tremor_cal_s);
        enter(State::CalibrateTremor);
      } else if (eb == Button::Event::Short) {
        battery_show_t_ = 2.0f;
      }
      break;

    case State::Pose:
      q_cmd_ = in.q_meas;  // motors limp: follow the hand-bent position
      if (ea == Button::Event::Short) {
        if (GimbalKinematics::nearGimbalLock(in.q_meas)) {
          error_t_ = cfg_.error_show_s;  // middle joint near 90 deg: refuse, stay in POSE
          pending_haptic_ += 3;
        } else {
          q_home_ = in.q_meas;
          storage_.savePose(head.type, q_home_);
          if (profile_.valid) startStabilize(up);
          else { cal_.start(cfg_.fs_hz, cfg_.tremor_cal_s); enter(State::CalibrateTremor); }
        }
      }
      break;

    case State::CalibrateTremor:
      // Motors hold the head stiff, so head motion == handle motion while we listen.
      q_cmd_ = q_home_;
      cal_.feed(gyro);
      if (ea == Button::Event::Short) { enter(State::Idle); break; }
      if (cal_.status() == TremorCalibrator::Status::Done) {
        profile_ = cal_.result();
        storage_.saveProfile(profile_);
        startStabilize(up);
      } else if (cal_.status() == TremorCalibrator::Status::Failed) {
        error_t_ = cfg_.error_show_s;
        pending_haptic_ += 3;
        enter(State::Idle);
      }
      break;

    case State::Stabilize:
      q_cmd_ = stab_.update(gyro, up, dt);
      if (ea == Button::Event::Short) enter(State::Idle);
      else if (ea == Button::Event::Long) enter(State::Pose);
      else if (eb == Button::Event::Long) { cal_.start(cfg_.fs_hz, cfg_.tremor_cal_s); enter(State::CalibrateTremor); }
      break;

    case State::LowBattery:
      if (in.vbat > cfg_.vbat_ok && t_state_ > 2.0f) { low_batt_t_ = 0; enter(State::NoHead); heads_ = HeadDetector(); }
      break;

    case State::Fault:
      // Leave FAULT when the shorted head is removed OR replaced by anything that is not shorted.
      // Resetting the detector makes it re-announce the new head from NO_HEAD.
      if (eb == Button::Event::Long || (head_changed && head.type != HeadType::Shorted)) {
        heads_ = HeadDetector();
        enter(State::NoHead);
      }
      break;
  }

  // ---- outputs -------------------------------------------------------------
  out.q_cmd = q_cmd_;
  out.voltage_limit = head.voltage_limit;
  switch (state_) {
    case State::MoveToPose: case State::Idle: case State::CalibrateTremor: case State::Stabilize:
      out.motor_mode = MotorMode::Position; break;
    case State::Pose:
      out.motor_mode = MotorMode::Free; break;
    default:
      out.motor_mode = MotorMode::Off; break;
  }

  if (error_t_ > 0) { error_t_ -= dt; out.led = Led::Error; }
  else if (battery_show_t_ > 0) {
    battery_show_t_ -= dt;
    out.led = Led::Battery;
    out.led_level = clampf((in.vbat - 9.6f) / (12.6f - 9.6f), 0, 1);
  } else {
    switch (state_) {
      case State::Boot: case State::CalibrateSensors: out.led = Led::Boot; break;
      case State::NoHead: out.led = Led::NoHead; break;
      case State::MoveToPose: case State::Idle: out.led = Led::Idle; break;
      case State::Pose: out.led = Led::Pose; break;
      case State::CalibrateTremor: out.led = Led::Calibrating; out.led_level = cal_.progress(); break;
      case State::Stabilize: out.led = Led::Stabilizing; break;
      case State::LowBattery: out.led = Led::LowBattery; break;
      case State::Fault: out.led = Led::Error; break;
    }
  }
  out.haptic_ok = state_ != State::Boot && state_ != State::CalibrateSensors &&
                  state_ != State::Fault && state_ != State::LowBattery;
  out.haptic_pulses = pending_haptic_;
  pending_haptic_ = 0;
  return out;
}

}  // namespace mps
