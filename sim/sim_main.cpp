// Software-in-the-loop runner: feeds synthetic IMU data through the exact firmware Controller,
// plays the user's button presses, and models the 3 gimbal motors as a 2nd-order position loop.
//
// usage: sim_runner <imu.csv> <out.csv> <head_ohms> <q1_deg> <q2_deg> <q3_deg>
//   imu.csv columns: t,gx,gy,gz,ax,ay,az   (rad/s, m/s^2, 1 kHz)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Controller.h"

using namespace mps;

struct Sample { float t, gx, gy, gz, ax, ay, az; };

// Motor + SimpleFOC angle loop approximation: wn ~ 25 Hz, zeta 0.8, 1 ms transport delay.
struct MotorModel {
  float wn = 2 * kPi * 25.0f, zeta = 0.8f;
  float pos = 0, vel = 0, delayed_cmd = 0;
  void step(float cmd, float dt) {
    float acc = wn * wn * (delayed_cmd - pos) - 2 * zeta * wn * vel;
    vel += acc * dt;
    pos += vel * dt;
    delayed_cmd = cmd;
  }
};

int main(int argc, char** argv) {
  if (argc < 7) {
    std::fprintf(stderr, "usage: %s imu.csv out.csv head_ohms q1 q2 q3(deg)\n", argv[0]);
    return 2;
  }
  FILE* f = std::fopen(argv[1], "r");
  if (!f) { std::perror(argv[1]); return 1; }
  std::vector<Sample> data;
  char line[256];
  if (!std::fgets(line, sizeof line, f)) {  // header
    std::fprintf(stderr, "%s: empty file\n", argv[1]);
    std::fclose(f);
    return 1;
  }
  Sample s;
  while (std::fscanf(f, "%f,%f,%f,%f,%f,%f,%f", &s.t, &s.gx, &s.gy, &s.gz, &s.ax, &s.ay, &s.az) == 7) data.push_back(s);
  std::fclose(f);

  float head_ohms = float(std::atof(argv[3]));
  Vec3 pose{float(std::atof(argv[4])) * kDeg, float(std::atof(argv[5])) * kDeg, float(std::atof(argv[6])) * kDeg};

  MemoryStorage store;
  Controller ctl(store);
  MotorModel m[3];
  FILE* o = std::fopen(argv[2], "w");
  std::fprintf(o, "t,state,qc1,qc2,qc3,q1,q2,q3,d1,d2,d3,f0\n");

  // Scripted user: boot, long-press A to POSE at 3.5 s, bend head, short-press A at 5 s.
  auto btnA = [](float t) {
    return (t > 3.5f && t < 4.7f) || (t > 5.0f && t < 5.2f);
  };

  Inputs in;
  in.head_volts = HeadId::ohmsToVolts(head_ohms);
  for (size_t i = 0; i < data.size(); ++i) {
    const Sample& d = data[i];
    in.dt = 0.001f;
    in.gyro = {d.gx, d.gy, d.gz};
    in.accel = {d.ax, d.ay, d.az};
    in.btn_a = btnA(d.t);
    in.q_meas = {m[0].pos, m[1].pos, m[2].pos};
    Outputs out = ctl.step(in);

    if (out.motor_mode == MotorMode::Position) {
      for (int k = 0; k < 3; ++k) m[k].step(out.q_cmd[k], in.dt);
    } else if (ctl.state() == State::Pose && d.t > 4.7f) {
      // the user's hand bends the limp head to the chosen pose
      for (int k = 0; k < 3; ++k) { m[k].pos = pose[k]; m[k].vel = 0; m[k].delayed_cmd = pose[k]; }
    }
    const Vec3& tr = ctl.stabilizer().tremorEstimate();
    std::fprintf(o, "%.4f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f\n", d.t, stateName(ctl.state()),
                 out.q_cmd.x, out.q_cmd.y, out.q_cmd.z, m[0].pos, m[1].pos, m[2].pos, tr.x, tr.y, tr.z,
                 ctl.profile().f0_hz);
  }
  std::fclose(o);
  std::printf("head=%s f0=%.2f Hz bw=%.2f Hz amp=%.2f deg valid=%d final_state=%s\n", ctl.head().name,
              ctl.profile().f0_hz, ctl.profile().bw_hz, ctl.profile().amp_rad / kDeg, ctl.profile().valid,
              stateName(ctl.state()));
  return 0;
}
