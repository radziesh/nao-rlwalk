#include "core.h"
#include <math.h>
#include <string.h>

namespace rl {

static const int CALIB_MS = 1000, TAKE_MS = 600, SETTLE_MS = 2000, HOLD_MS = 1500;      // HOLD = BLEND: commands are accepted as soon as the policy has full control
static const float BLEND_MS = 1500.f;
// Reference from simulation: start pose on a flat floor (nao/robot_sim.py: pitch 0 +- 0.001 rad)
static const float ANG0[2] = {0.f, 0.f}, ACC0[2] = {0.f, 0.f};
static const float ANG_TAU = 0.5f;          // [s] torso angle filter
static const float HEAD_MAX = 0.2f;         // [rad/s] largest heading correction; HEAD_WIN = largest remembered yaw error
static const float HEAD_WIN = 0.5f, HEAD_TAU = 0.8f;   // heading low-pass [s]
static const float DOWN_ANG = 0.524f, DOWN_KG = 0.6f;   // 'down' fall: torso past 30 deg, feet carry under 0.6 kg ...
static const int DOWN_N = 30;                           // ... for 0.3 s
static const float LEAN_ANG = 0.611f, LEAN2_ANG = 0.436f;     // 35 and 25 deg ...
static const int LEAN_N = 25, LEAN2_N = 100;                   // ... for 0.25 s and 1 s
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }   // VC++ 2010 has no fminf/fmaxf
static const float TRIM_MAX = 2.5f * 0.0174533f, TRIM_TAU = 2.f;    // roll trim: limit [rad], adaptation time constant [s]
// walking roll trim: the real robot leans ~1.5-2 deg to the left while walking although it stands even (rlwalk_log_gap8: A, Q, W 40 %);
// while walking, a second ankle-roll offset slowly removes the mean sideways lean, faded in/out over 0.5 s, kept between walks
static const float WTRIM_MAX = 2.f * 0.0174533f, WTRIM_TAU = 2.f, WROLL_TAU = 1.f;

Core::Core() : st_(IDLE), why_(""), req_(0), reqWhy_(""), dry_(false), settle_(false), fresh_(true), t0_(0), tLast_(0), tPhase_(0),
               n_(0), late_(0), limpTicks_(0), downN_(0), leanN_(0), lean2N_(0), calN_(0), fsr_(0.), accSign_(1.f), tilt_(0.f), weight_(0.f),
               log_(new float[NLOG * LOGROWS]) {
  memset(log_, 0, sizeof(float) * NLOG * LOGROWS);
  armed_ = false; prepN_ = upN_ = 0;
  nl_ = tB_ = 0; gain_ = 1.f; hk_ = 2.f; hd_ = hf_ = 0.f; trim_ = trimSet_ = 0.f; trimAuto_ = true; trimW_ = rollF_ = aW_ = trimEff_ = 0.f; fsrL_ = 0.; calStart_ = true; angInit_ = false; angEst_[0] = angEst_[1] = 0.f;
  for (int i = 0; i < 2; i++) { angOff_[i] = accOff_[i] = 0.f; angSum_[i] = 0.; }
  for (int i = 0; i < 3; i++) { cmd_[i] = 0.f; bias_[i] = 0.f; used_[i] = 0.f; }
  nao_default_pose(q0_);
  memcpy(q_, q0_, sizeof q_);
}

// Difference of DCM clock times [ms]: the clock can be negative and wraps around
static int since(int now, int then) { return (int)((unsigned)now - (unsigned)then); }

void Core::go(State s, const char *why) { why_ = why; fresh_ = true; st_ = s; }

// Log every DCM cycle: time since calibration, sensors, last command, velocity, state, whether a policy step ran
void Core::logRow(int now, const float *r, int policyStep) {
  float *L = log_ + NLOG * (nl_ % LOGROWS);
  L[0] = since(now, tB_) * 0.001f;
  memcpy(L + 1, r, sizeof(float) * NRAW);
  memcpy(L + 1 + NRAW, q_, sizeof q_);
  memcpy(L + 1 + NRAW + NQ, used_, sizeof used_);
  L[1 + NRAW + NQ + 3] = (float)st_;
  L[1 + NRAW + NQ + 4] = (float)policyStep;
  nl_++;
}

void Core::standing() { armed_ = true; }
void Core::prep() { armed_ = false; prepN_ = upN_ = 0; req_ = 0; limpTicks_ = 0; downN_ = leanN_ = lean2N_ = 0; n_ = late_ = 0; dry_ = false; go(PREP, "standing up"); }

void Core::begin(bool dry) {
  if (!dry && st_ != PREP) return;          // the head was touched while standing up
  dry_ = dry; settle_ = false; n_ = late_ = calN_ = nl_ = 0; fsr_ = 0.; fsrL_ = 0.; tB_ = 0; calStart_ = true;
  if (dry) { req_ = 0; limpTicks_ = 0; }
  for (int i = 0; i < 6; i++) sum_[i] = 0.;
  angSum_[0] = angSum_[1] = 0.;
  for (int i = 0; i < 3; i++) { sq_[i] = 0.; cmd_[i] = 0.f; used_[i] = 0.f; }
  memcpy(q_, q0_, sizeof q_);
  go(CALIB, "calibration");
}

void Core::done(const char *w) { if (st_ == PREP) go(DONE, w); }
void Core::fail(const char *w) { go(FAILED, w); }
void Core::softStop(const char *w) { if (req_ < 1) { reqWhy_ = w; req_ = 1; } }
void Core::stopNow(const char *w) { if (req_ < 2) { reqWhy_ = w; req_ = 2; } }
void Core::limpNow(const char *w) { if (req_ < 3) { reqWhy_ = w; req_ = 3; } }
void Core::setCmd(const float c[3]) { for (int i = 0; i < 3; i++) cmd_[i] = c[i]; }

void Core::tick(const float *s, int now, Out &o) {
  tick0(s, now, o);
  if (o.pos) { o.q[5] += trimEff_; o.q[10] += trimEff_; }   // ankle roll trim on everything sent while the module drives the joints
}

void Core::tick0(const float *s, int now, Out &o) {
  o.pos = false; o.stiff = -1; o.ms = 20;     // 40 ms gave a larger ankle delay and stronger rocking on the robot (rlwalk_log2)
  if (st_ == LIMP) {                        // repeat for 1 s in case somebody is still turning the motors on
    if (limpTicks_ < 100) { limpTicks_++; if (!dry_) o.stiff = 0; }
    return;
  }
  if (st_ != PREP && st_ != CALIB && st_ != TAKEOVER && st_ != RUN && st_ != FINISH) return;

  float r[NRAW];
  for (int i = 0; i < 44; i++) r[i] = s[i];
  if (st_ != CALIB && st_ != PREP) for (int i = 0; i < 3; i++) { r[i] -= bias_[i]; }
  if (st_ != CALIB && st_ != PREP) {
    r[3] *= accSign_; r[5] *= accSign_;
    for (int i = 0; i < 2; i++) { r[3 + i] -= accOff_[i]; r[6 + i] -= angOff_[i]; }   // IMU offset from calibration
  }   // NAO V5: accelerometer X and Z axes are reversed relative to the simulation, Y is the same (robot_data/measure_joints.csv)
  // Angle for the safety checks: fast changes from the gyroscope, slow ones from the board (which mixes acceleration into the angle).
  // The policy gets the raw board angle and filters it itself (nao_policy.c), exactly as in training.
  if (!angInit_ || st_ == CALIB || st_ == PREP) { angEst_[0] = r[6]; angEst_[1] = r[7]; angInit_ = true; }
  for (int i = 0; i < 2; i++) {
    angEst_[i] += r[i] * 0.01f;
    angEst_[i] += (r[6 + i] - angEst_[i]) * (0.01f / ANG_TAU);
  }
  r[44] = s[44] > s[45] ? s[44] : s[45];
  r[45] = s[46] > s[47] ? s[46] : s[47];
  tilt_ = 57.29578f * (fabsf(angEst_[0]) > fabsf(angEst_[1]) ? fabsf(angEst_[0]) : fabsf(angEst_[1]));

  // Safety checks in every DCM cycle
  bool head = s[48] > 0.5f || s[49] > 0.5f || s[50] > 0.5f;
  float rf[NRAW]; memcpy(rf, r, sizeof rf); rf[6] = angEst_[0]; rf[7] = angEst_[1];
  if (st_ == PREP && prepN_ < 100) {        // already on its feet with an upright torso during the first second: it will not use its hands to get up
    float kg = 0.f; for (int i = 36; i < 44; i++) kg += s[i];
    if (kg > 2.f && fabsf(s[6]) < .35f && fabsf(s[7]) < .35f) upN_++;
    if (++prepN_ == 100 && upN_ == 100) armed_ = true;
  }
  // Sat down or slumped without falling flat (robot_data/rlwalk_log_real_robot_pushes_1.csv: pushed from the front it squatted backwards,
  // knees 93 deg, torso at 43 deg, feet unloaded, and stayed so): torso past 30 deg with both feet nearly unloaded for 0.3 s.
  float kgNow = 0.f; for (int i = 36; i < 44; i++) kgNow += s[i];
  bool down = (fabsf(angEst_[0]) > DOWN_ANG || fabsf(angEst_[1]) > DOWN_ANG) && kgNow < DOWN_KG;
  downN_ = down ? downN_ + 1 : 0;
  // Slow falls onto the hands or knees with the feet still loaded: torso past 35 deg for 0.25 s or past 25 deg for 1 s
  // (catching itself on the real robot: at most 25 deg for a moment, robot_data/rlwalk_log_real_robot_100percent.csv).
  float lean = fabsf(angEst_[0]) > fabsf(angEst_[1]) ? fabsf(angEst_[0]) : fabsf(angEst_[1]);
  leanN_ = lean > LEAN_ANG ? leanN_ + 1 : 0;
  lean2N_ = lean > LEAN2_ANG ? lean2N_ + 1 : 0;
  bool fell = (st_ != PREP || armed_) && (nao_fallen(rf) || downN_ >= DOWN_N || leanN_ >= LEAN_N || lean2N_ >= LEAN2_N);
  if (head || fell || req_ == 3) {
    go(LIMP, head ? "head touch" : (fell ? "fall" : reqWhy_));
    limpTicks_ = 1;
    if (!dry_) o.stiff = 0;
    return;
  }
  if (st_ == PREP) return;
  {                                         // heading hold: yaw since the straight walk began (gyro after bias; reset on Q/E, standing, stopping)
    bool straight = st_ == RUN && !settle_ && !req_ && fabsf(cmd_[2]) < 0.01f && fabsf(cmd_[0]) + fabsf(cmd_[1]) >= 0.03f;
    hd_ = straight ? clampf(hd_ + r[2] * 0.01f, -HEAD_WIN, HEAD_WIN) : 0.f;
    // The torso swings in yaw by 3-5 deg every step; reacting to that made the turn command jump every quarter second and the robot shake
    // (robot_data/rlwalk_log_100percent2.csv, pure W). Only the heading averaged over about a gait cycle is corrected.
    hf_ = straight ? hf_ + (hd_ - hf_) * (0.01f / HEAD_TAU) : 0.f;
  }
  if (fresh_) { fresh_ = false; tPhase_ = now; tLast_ = (int)((unsigned)now - 20u); }
  if (calStart_) { calStart_ = false; tB_ = now; }
  int t = since(now, tPhase_);

  if (st_ == CALIB) {
    if (req_) { memcpy(qf_, q0_, sizeof qf_); go(dry_ ? DONE : FINISH, reqWhy_); return; }
    for (int i = 0; i < 6; i++) sum_[i] += s[i];
    for (int i = 0; i < 3; i++) sq_[i] += (double)s[i] * s[i];
    for (int i = 36; i < 44; i++) fsr_ += s[i];
    for (int i = 36; i < 40; i++) fsrL_ += s[i];
    angSum_[0] += s[6]; angSum_[1] += s[7];
    calN_++;
    logRow(now, r, 0);
    if (t < CALIB_MS) return;
    double m[6], g = 0.;
    const char *err = 0;
    for (int i = 0; i < 6; i++) m[i] = sum_[i] / calN_;
    for (int i = 3; i < 6; i++) g += m[i] * m[i];
    for (int i = 0; i < 3; i++) {
      if (sq_[i] / calN_ - m[i] * m[i] > 0.01) err = "the robot is moving during calibration";
      if (!(fabs(m[i]) < 0.3)) err = "gyroscope bias too large";
      bias_[i] = (float)m[i];
    }
    g = sqrt(g);
    if (!(g > 8. && g < 11.5) || !(fabs(m[5]) > 8.)) err = "strange accelerometer reading";
    accSign_ = m[5] > 0. ? 1.f : -1.f;
    // The robot stands in the start pose on a flat floor: the difference from simulation is the sensor offset (mounting, factory calibration)
    accOff_[0] = (float)(m[3] * accSign_) - ACC0[0]; accOff_[1] = (float)m[4] - ACC0[1];
    for (int i = 0; i < 2; i++) angOff_[i] = (float)(angSum_[i] / calN_) - ANG0[i];
    if (fabsf(angOff_[0]) > 0.07f || fabsf(angOff_[1]) > 0.07f || fabsf(accOff_[0]) > 1.2f || fabsf(accOff_[1]) > 1.2f)
      err = "the robot is not standing upright (the floor must be flat during calibration)";
    weight_ = (float)(fsr_ / calN_);
    if (!trimAuto_) trim_ = trimSet_;        // automatic: kept from the previous start and adapted while standing (below)
    if (err) { go(FAILED, err); return; }
    if (!dry_) { memcpy(o.q, q0_, sizeof o.q); o.pos = true; o.ms = 300; o.stiff = 1; }
    go(TAKEOVER, "taking over control");
    return;
  }
  if (st_ == TAKEOVER) {
    if (t < TAKE_MS) { logRow(now, r, 0); return; }
    nao_reset();
    go(RUN, "running");
    t0_ = tPhase_ = now; tLast_ = (int)((unsigned)now - 20u); t = 0;
  }
  if (since(now, tLast_) < 15) { logRow(now, r, 0); return; }   // policy every 20 ms (every second DCM cycle)
  if (since(now, tLast_) > 25) late_++;
  tLast_ = now;

  if (st_ == FINISH) {
    float T = req_ == 2 ? 500.f : 1500.f, a = t / T;
    if (a > 1.f) a = 1.f;
    for (int i = 0; i < NQ; i++) o.q[i] = qf_[i] + (q0_[i] - qf_[i]) * a;
    o.pos = !dry_;
    if (t >= T + 300.f) go(DONE, why_);
    return;
  }

  // RUN
  if (req_ == 2) { memcpy(qf_, q_, sizeof qf_); go(FINISH, reqWhy_); return; }
  if (req_ == 1 && !settle_) { settle_ = true; tPhase_ = now; t = 0; }
  if (settle_ && t >= SETTLE_MS) { memcpy(qf_, q_, sizeof qf_); go(FINISH, reqWhy_); return; }
  int run = since(now, t0_);
  for (int i = 0; i < 3; i++) used_[i] = (settle_ || run < HOLD_MS) ? 0.f : cmd_[i];
  if (hf_ != 0.f && run >= HOLD_MS) used_[2] = clampf(-hk_ * hf_, -HEAD_MAX, HEAD_MAX);
  // A/D together with a strong Q/E: |vy|/0.07 + |wz|/0.6 above 1.7 fell in simulation (A/D 100 % + Q/E 80-100 %), so the side speed gives way
  { float vmax = 0.07f * (1.7f - fabsf(used_[2]) / 0.6f); if (vmax < 0.f) vmax = 0.f; used_[1] = clampf(used_[1], -vmax, vmax); }
  float tgt[NQ];
  // Automatic roll trim: while the policy stands still and calm, move the trim until both feet carry the same load. With both feet down
  // the split is reliable only under the policy (simulation: 0.0715 of (R-L)/(R+L) per degree of ankle-roll offset); under ALMotion it is not.
  if (trimAuto_ && !settle_ && run > 800 && used_[0] == 0.f && used_[1] == 0.f && used_[2] == 0.f && fabsf(r[0]) < .3f && fabsf(r[1]) < .3f) {
    float fl = r[36] + r[37] + r[38] + r[39], fr = r[40] + r[41] + r[42] + r[43];
    if (fl + fr > 1.5f && fl > .3f && fr > .3f)
      trim_ = clampf(trim_ + (fr - fl) / (fl + fr) / 0.0715f * 0.0174533f * 0.02f / TRIM_TAU, -TRIM_MAX, TRIM_MAX);
  }
  bool walk = used_[0] != 0.f || used_[1] != 0.f || used_[2] != 0.f;
  if (trimAuto_ && walk && run > 800 && fabsf(r[0]) < .6f && fabsf(r[1]) < .6f) {   // not after a push
    rollF_ += (angEst_[0] - rollF_) * 0.01f / WROLL_TAU;
    trimW_ = clampf(trimW_ + rollF_ * 0.01f / WTRIM_TAU, -WTRIM_MAX, WTRIM_MAX);   // leaning left (roll < 0): trim < 0 moves the load right
  } else if (!walk) rollF_ = 0.f;
  aW_ += ((walk && trimAuto_ ? 1.f : 0.f) - aW_) * 0.01f / .5f;
  trimEff_ = trim_ + aW_ * trimW_;
  r[8 + 5] -= trimEff_; r[8 + 10] -= trimEff_;  // ankle-roll encoders as the policy knows them (see setRollTrim)
  int rc = nao_step(r, used_, tgt);   // FSR -> 'loaded / hanging' in robot/nao_policy.c
  if (rc) {
    go(LIMP, rc == 1 ? "fall" : "bad sensor data");
    limpTicks_ = 1;
    if (!dry_) o.stiff = 0;
    return;
  }
  float a = run / BLEND_MS;                 // the policy takes over the joints gradually
  if (a > 1.f) a = 1.f;
  a *= gain_;                               // diagnostics: RLWalk.setGain
  for (int i = 0; i < NQ; i++) o.q[i] = q_[i] = q0_[i] + (tgt[i] - q0_[i]) * a;
  o.pos = !dry_;
  logRow(now, r, 1);
  n_++;
}

}

#ifdef RLWALK_TEST      // simple C API for Python tests (webots/controllers/nao_rl)
#define T extern "C" __declspec(dllexport)
static rl::Core *C;
T void t_new() { C = new rl::Core(); }
T void t_prep() { C->prep(); }
T void t_begin(int dry) { C->begin(dry != 0); }
T void t_req(int k) { if (k == 1) C->softStop("stop"); else if (k == 2) C->stopNow("STOP"); else C->limpNow("limp"); }
T void t_cmd(const float *c) { C->setCmd(c); }
T int t_tick(const float *s, int now, float *q, int *ms, int *stiff) {
  rl::Out o;
  C->tick(s, now, o);
  *ms = o.ms; *stiff = o.stiff;
  if (o.pos) memcpy(q, o.q, sizeof o.q);
  return o.pos;
}
T int t_state() { return C->state(); }
T void t_gain(float g) { C->setGain(g); }
T void t_heading(float k) { C->setHeading(k); }
T void t_trim(float deg, int a) { C->setRollTrim(deg, a != 0); }
T float t_trimv() { return C->rollTrim(); }
T float t_trimw() { return C->walkTrim(); }
T float t_used(int i) { return C->lastCmd()[i]; }
T const char *t_why() { return C->why(); }
#endif
