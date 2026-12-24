// Walking logic without NAOqi: the same code runs in the robot module and in the PC tests.
#ifndef RLWALK_CORE_H
#define RLWALK_CORE_H

extern "C" {
void nao_reset(void);
int nao_step(const float *raw, const float *cmd, float *target);
int nao_fallen(const float *raw);
void nao_default_pose(float *q);
}

namespace rl {

enum { NRAW = 46, NQ = 17, NSENS = 51, NLOG = 1 + NRAW + NQ + 3 + 2, LOGROWS = 30000 };  // log every 10 ms (each DCM cycle): last 5 min
enum State { IDLE, PREP, CALIB, TAKEOVER, RUN, FINISH, DONE, LIMP, FAILED };

struct Out {
  bool pos;        // send positions q within ms
  float q[NQ];
  int ms;
  int stiff;       // -1 no change, 0 all motors limp immediately, 1 working stiffness
};

class Core {
public:
  Core();
  // Called from other threads
  void prep();                              // ALMotion sets the pose; we watch the head and falls
  void standing();                          // ALMotion has reached a standing pose: falls count from now on
  void begin(bool dry);                     // the robot stands in the start pose: calibration and walking
  void done(const char *why);               // standing up finished, ALMotion keeps the robot standing
  void fail(const char *why);
  void softStop(const char *why);           // bring the feet together, stand 2 s, finish
  void stopNow(const char *why);            // immediately and smoothly to the start pose
  void limpNow(const char *why);            // motors limp immediately
  void setCmd(const float c[3]);
  // Called from the DCM thread every cycle (10 ms). No allocation or system calls.
  // s[51]: gyro3 acc3 angle2 q17 current11 FSR8 bumpers4 head3
  void tick(const float *s, int nowMs, Out &o);

  State state() const { return st_; }
  const char *why() const { return why_; }
  float tilt() const { return tilt_; }
  float latePct() const { return n_ ? 100.f * late_ / n_ : 0.f; }
  const float *lastCmd() const { return used_; }
  int steps() const { return n_; }
  float bias(int i) const { return bias_[i]; }
  float weight() const { return weight_; }
  const float *log() const { return log_; }
  int logRows() const { return nl_; }
  void setGain(float g) { gain_ = g < 0.f ? 0.f : (g > 1.f ? 1.f : g); }   // policy share (diagnostics), 1 = normal
  float gain() const { return gain_; }
  // Heading hold: while walking without a turn command (Q/E), the yaw from the gyroscope since the start of the straight walk is corrected
  // with wz = -k * yaw (at most HEAD_MAX). The real robot is slightly asymmetric and drifts (cref, W 20 %: ~5 deg/s to its right). 0 = off.
  void setHeading(float k) { hk_ = k < 0.f ? 0.f : (k > 3.f ? 3.f : k); }
  float headingGain() const { return hk_; }
  float heading() const { return hd_; }
  // Roll trim of both ankles [rad]: the real joints sit a little off their encoders' zero (this robot: ~1.5-2 deg, more weight on the right
  // foot and longer right stance, robot_data/rlwalk_log_real_robot_5.csv; reproduced in simulation by a 2 deg ankle-roll encoder offset).
  // Commands get +trim, the policy sees encoders -trim. Auto (default): adapted while the policy stands still until both feet carry the
  // same load; kept between starts. Manual: a fixed value.
  void setRollTrim(float deg, bool autoTrim) { trimAuto_ = autoTrim; trimSet_ = deg * 0.0174533f; trim_ = autoTrim ? 0.f : trimSet_; }
  float rollTrim() const { return trim_; }
  float walkTrim() const { return trimW_; }   // extra ankle-roll trim while walking [rad], see WTRIM_* in core.cpp
  bool rollTrimAuto() const { return trimAuto_; }
  float angOff(int i) const { return angOff_[i]; }
  float accOff(int i) const { return accOff_[i]; }

private:
  void go(State s, const char *why);
  void logRow(int now, const float *r, int policyStep);
  volatile State st_;
  const char *volatile why_;
  volatile int req_;                        // 0 nothing, 1 soft stop, 2 stop, 3 limp
  const char *volatile reqWhy_;
  volatile float cmd_[3];
  bool dry_, settle_, fresh_, calStart_;                // fresh_: start of a phase (the DCM clock can be negative!)
  volatile bool armed_;                     // standing up: fall detection on (getting up from the floor tilts the torso legitimately)
  int prepN_, upN_;
  int t0_, tLast_, tPhase_, n_, late_, limpTicks_, calN_, nl_, tB_, downN_, leanN_, lean2N_;
  float gain_, angEst_[2], angOff_[2], accOff_[2], hk_, hd_, hf_, trim_, trimSet_, trimW_, rollF_, aW_, trimEff_;
  bool trimAuto_;
  double fsrL_;
  void tick0(const float *s, int nowMs, Out &o);
  double angSum_[2];
  bool angInit_;
  double sum_[6], sq_[3], fsr_;
  float bias_[3], accSign_, tilt_, weight_, q0_[NQ], q_[NQ], qf_[NQ], used_[3];
  float *log_;
};

}
#endif
