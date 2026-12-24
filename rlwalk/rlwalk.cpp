#include "rlwalk.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <algorithm>
#include <boost/bind.hpp>
#include <alcommon/albroker.h>
#include <alcommon/alproxy.h>
#include <alerror/alerror.h>
#include <almemoryfastaccess/almemoryfastaccess.h>
#include <alproxies/alautonomouslifeproxy.h>
#include <alproxies/almemoryproxy.h>
#include <alproxies/almotionproxy.h>
#include <alproxies/alrobotpostureproxy.h>
#include <alproxies/dcmproxy.h>
#include <qi/log.hpp>

#define LOG qiLogInfo("RLWalk")
#define ERR qiLogError("RLWalk")

static const std::string P = "Device/SubDeviceList/";
#ifdef _WIN32
// Simulation only: number of finished DCM cycles in shared memory. NAOqi on Windows sometimes stalls for 0.1-0.5 s (the robot never does: at most 17 ms
// between cycles in its logs), so Webots waits for this counter instead of letting the robot fall with frozen commands.
#include <windows.h>
// The simulator SDK has no motor currents and no yaw gyroscope either (both exist on the robot and the network uses them): Webots writes them here.
struct SimShared { LONG tick; float gz, cur[11]; LONG valid; };
static volatile SimShared *sim() {
  static volatile SimShared *p = 0;
  if (!p) {
    HANDLE h = CreateFileMappingA(INVALID_HANDLE_VALUE, 0, PAGE_READWRITE, 0, sizeof(SimShared), "rlwalk_sim");
    if (h) p = (volatile SimShared *)MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(SimShared));
  }
  return p;
}
static const char *LOGFILE = "rlwalk_log.csv";       // Webots: NAOqi working directory
#else
static const char *LOGFILE = "/home/nao/rlwalk_log.csv";
#endif
// Order as in nao/config.py. HipYawPitch is a single motor: we read the left one and write to both keys.
static const char *ACT[17] = {"LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
                              "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll",
                              "LShoulderPitch", "LShoulderRoll", "LElbowRoll", "RShoulderPitch", "RShoulderRoll", "RElbowRoll"};
// Joints held in place; hands always closed
static const char *HELD[8] = {"HeadYaw", "HeadPitch", "LElbowYaw", "RElbowYaw", "LWristYaw", "RWristYaw", "LHand", "RHand"};
static const float HELDQ[8] = {0.f, 0.f, -1.25f, 1.25f, 0.f, 0.f, 0.f, 0.f};
static const int NJ = 1 + 17 + 8;           // RHipYawPitch + ACT + HELD

static double nowS() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + 1e-9 * t.tv_nsec; }
static std::string joint(int i) { return i == 0 ? "RHipYawPitch" : (i < 18 ? ACT[i - 1] : HELD[i - 18]); }

RLWalk::RLWalk(boost::shared_ptr<AL::ALBroker> broker, const std::string &name)
    : AL::ALModule(broker, name), busy_(false), quit_(false), dry_(false), joined_(true), resetRemote_(false), ready_(false),
      batt_(1.f), temp_(0.f), upOnly_(false), fmOn_(true), fmOff_(false), kAnk_(1.f), kLeg_(1.f) {
#ifdef _WIN32
  fmOn_ = false;                             // simulation: nothing to break
#endif
  setModuleDescription("NAO V5 walking controlled by a neural network (RL), synchronous with the DCM.");
  functionName("start", getName(), "Start balancing / walking: if the robot already stands, the policy starts at once (1 s to its start pose), otherwise it first stands up slowly");
  BIND_METHOD(RLWalk::start);
  functionName("standUp", getName(), "Only stand up through ALMotion / ALRobotPosture, also from the floor; the policy does not start. Head touch = motors limp");
  BIND_METHOD(RLWalk::standUp);
  functionName("dry", getName(), "Sensors and computation only, no motion");
  BIND_METHOD(RLWalk::dry);
  functionName("stop", getName(), "Stop, sit down and turn the motors off");
  BIND_METHOD(RLWalk::stop);
  functionName("limp", getName(), "Release all motors immediately (the robot will collapse)");
  BIND_METHOD(RLWalk::limp);
  functionName("setVelocity", getName(), "Walking velocity when the UDP joystick is not in control; must be repeated, after 0.5 s without a call the robot stops walking");
  addParam("vx", "forward [m/s], -0.12..0.30");
  addParam("vy", "left [m/s], -0.07..0.07");
  addParam("wz", "left turn [rad/s], -0.6..0.6");
  BIND_METHOD(RLWalk::setVelocity);
  functionName("setFallManager", getName(), "NAOqi Fall Manager while the policy is running: true = stays on (default on the robot), false = off from the next start, on again at the end");
  addParam("on", "true / false; false needs the consent from robot/fall_manager.py allow");
  BIND_METHOD(RLWalk::setFallManager);
  functionName("setGain", getName(), "Diagnostics: policy share 0..1 (0 = holds the start pose through the DCM), effective from the next start");
  addParam("g", "0..1, normally 1");
  BIND_METHOD(RLWalk::setGain);
  functionName("setHeading", getName(), "Heading hold while walking without Q/E: turn correction = -k * yaw since the straight walk began (at most 0.2 rad/s); 0 = off, default 2");
  addParam("k", "0..3 [1/s], default 2");
  BIND_METHOD(RLWalk::setHeading);
  functionName("setRollTrim", getName(), "Ankle-roll trim against the joints' zero offset (the robot leans to one side): degrees, + = more weight to the left; 99 = automatic: adapted while the robot stands still under the policy until both feet carry the same load (default)");
  addParam("deg", "-2.5..2.5, or 99 = auto");
  BIND_METHOD(RLWalk::setRollTrim);
  functionName("setStiffness", getName(), "Stiffness (Hardness) of the ankles and the rest of the legs 0.3..1, from the next start");
  addParam("ankle", "ankles AnklePitch/AnkleRoll, normally 1");
  addParam("leg", "hips and knees, normally 1");
  BIND_METHOD(RLWalk::setStiffness);
  functionName("getState", getName(), "Module state");
  setReturn("state", "description");
  BIND_METHOD(RLWalk::getState);
  functionName("selftest", getName(), "Network computation time on this processor");
  setReturn("result", "description");
  BIND_METHOD(RLWalk::selftest);
  apiT_ = -1e9; api_[0] = api_[1] = api_[2] = 0.f;
  pthread_mutex_init(&mtx_, 0);
  if (!remote_.ok()) ERR << "cannot open UDP port 17005, the joystick will not work" << std::endl;
  pthread_create(&aux_, 0, &RLWalk::auxEntry, this);
  LOG << "module loaded; nothing moves until RLWalk.start is called" << std::endl;
}

RLWalk::~RLWalk() {
  core_.limpNow("closing the module");
  if (active()) usleep(100000);
  quit_ = true;
  pthread_join(aux_, 0);
  if (!joined_) pthread_join(worker_, 0);
  conn_.disconnect();
}

bool RLWalk::active() const {
  rl::State s = core_.state();
  return s == rl::PREP || s == rl::CALIB || s == rl::TAKEOVER || s == rl::RUN || s == rl::FINISH;
}

std::string RLWalk::start() { return launch(false); }
std::string RLWalk::dry() { return launch(true); }
std::string RLWalk::standUp() { return launch(false, true); }

std::string RLWalk::launch(bool dry, bool up) {
  pthread_mutex_lock(&mtx_);
  std::string r = dry ? "test without motion; state: RLWalk.getState" : "standing up slowly (about 10 s); head touch = motors limp";
  if (busy_) r = "already running, RLWalk.stop first";
  else {
    if (!joined_) pthread_join(worker_, 0);
    busy_ = true; dry_ = dry; upOnly_ = up; ready_ = false; err_ = "";
    api_[0] = api_[1] = api_[2] = 0.f;
    joined_ = pthread_create(&worker_, 0, &RLWalk::workerEntry, this) != 0;
    if (joined_) { busy_ = false; r = "cannot create a thread"; }
  }
  pthread_mutex_unlock(&mtx_);
  return r;
}

std::string RLWalk::stop() { core_.softStop("RLWalk.stop"); return "stopping"; }

std::string RLWalk::limp() {
  core_.limpNow("RLWalk.limp");
  if (!active()) AL::ALMotionProxy(getParentBroker()).setStiffnesses(std::string("Body"), 0.0f);
  return "motors limp";
}

std::string RLWalk::setStiffness(const float &ankle, const float &leg) {
  kAnk_ = ankle < 0.3f ? 0.3f : (ankle > 1.f ? 1.f : ankle);
  kLeg_ = leg < 0.3f ? 0.3f : (leg > 1.f ? 1.f : leg);
  char b[80];
  snprintf(b, sizeof b, "stiffness: ankles %.2f, hips and knees %.2f (from the next start)", kAnk_, kLeg_);
  return b;
}

std::string RLWalk::setFallManager(const bool &on) {
  fmOn_ = on;
  return on ? "the Fall Manager stays on (from the next start)" : "the Fall Manager will be off while the policy is running (from the next start); RLWalk still detects falls itself";
}

// The Fall Manager releases the motors as soon as the centre of mass leaves the feet, which is normal while catching a push with a step.
void RLWalk::fallManager(bool on) {
  if (on ? !fmOff_ : (fmOn_ || dry_)) return;
  try {
    AL::ALMotionProxy motion(getParentBroker());
    motion.setFallManagerEnabled(on);
    bool now = !on;
    for (int i = 0; i < 20 && now != on; i++) { usleep(50000); now = motion.getFallManagerEnabled(); }     // the change takes effect with a delay
    fmOff_ = !now;
    LOG << "Fall Manager " << (now ? "on" : "off") << std::endl;
    if (now != on) err_ += on ? " | could not turn the Fall Manager back on" : " | the Fall Manager stays on (no consent)";
  } catch (const std::exception &e) { err_ += std::string(" | Fall Manager: ") + e.what(); ERR << e.what() << std::endl; }
}

std::string RLWalk::setRollTrim(const float &deg) {
  bool a = deg > 90.f;
  float d = a ? 0.f : (deg < -2.5f ? -2.5f : (deg > 2.5f ? 2.5f : deg));
  core_.setRollTrim(d, a);
  char b[80];
  if (a) snprintf(b, sizeof b, "roll trim: automatic from the FSR balance while standing (resets the learned value)");
  else snprintf(b, sizeof b, "roll trim %.2f deg from the next start", d);
  return b;
}

std::string RLWalk::setHeading(const float &k) {
  core_.setHeading(k);
  char b[80];
  snprintf(b, sizeof b, "heading hold %.2f 1/s%s", core_.headingGain(), core_.headingGain() > 0.f ? "" : " (off)");
  return b;
}

std::string RLWalk::setGain(const float &g) {
  core_.setGain(g);
  char b[64];
  snprintf(b, sizeof b, "policy share %.2f", core_.gain());
  return b;
}

std::string RLWalk::setVelocity(const float &vx, const float &vy, const float &wz) {
  if (!(fabsf(vx) < 10.f && fabsf(vy) < 10.f && fabsf(wz) < 10.f)) return "bad value";
  api_[0] = vx; api_[1] = vy; api_[2] = wz;       // limits are applied by the policy
  apiT_ = nowS();
  return "ok";
}

std::string RLWalk::getState() {
  static const char *N[] = {"ready", "standing up", "calibration", "taking over", "running", "stopping", "finished", "LIMP", "ERROR"};
  char b[800];
  snprintf(b, sizeof b, "%s%s (%s) | steps %d, late %.1f%% | tilt %.1f deg | weight from FSR %.2f kg | gyro bias %.3f %.3f %.3f | angle offset %.1f %.1f deg, acc %.2f %.2f | roll trim %.2f deg%s (walking %+.2f), heading %.1f deg (k %.1f) | share %.2f, stiffness %.2f/%.2f | battery %.0f%%, motor %.0f C | Fall Manager %s %s",
           dry_ ? "[no motion] " : "", N[core_.state()], core_.why(), core_.steps(), core_.latePct(), core_.tilt(), core_.weight(),
           core_.bias(0), core_.bias(1), core_.bias(2), 57.29578f * core_.angOff(0), 57.29578f * core_.angOff(1), core_.accOff(0), core_.accOff(1), 57.29578f * core_.rollTrim(), core_.rollTrimAuto() ? " auto" : "", 57.29578f * core_.walkTrim(), 57.29578f * core_.heading(), core_.headingGain(), core_.gain(), kAnk_, kLeg_, batt_ * 100.f, temp_, fmOff_ ? "off" : "on", err_.c_str());
  return b;
}

std::string RLWalk::selftest() {
  if (busy_) return "RLWalk.stop first";
  float raw[46] = {0}, q0[17], tgt[17], c[3] = {0.1f, 0.f, 0.f};
  nao_default_pose(q0);
  raw[5] = 9.81f;
  for (int i = 0; i < 17; i++) raw[8 + i] = q0[i];
  for (int i = 0; i < 8; i++) raw[36 + i] = 0.67f;
  std::vector<double> t(500);
  nao_reset();
  int rc = 0;
  for (size_t i = 0; i < t.size(); i++) { double a = nowS(); rc |= nao_step(raw, c, tgt); t[i] = nowS() - a; }
  nao_reset();
  std::sort(t.begin(), t.end());
  char b[160];
  snprintf(b, sizeof b, "rc=%d, median %.3f ms, p99 %.3f ms, max %.3f ms (safe: below 3 ms)", rc, t[250] * 1e3, t[495] * 1e3, t[499] * 1e3);
  return b;
}

// ---------------------------------------------------------------- DCM connection
void RLWalk::connect() {
  dcm_ = getParentBroker()->getSpecialisedProxy<AL::DCMProxy>("DCM");
  mem_ = getParentBroker()->getSpecialisedProxy<AL::ALMemoryProxy>("ALMemory");

  std::vector<std::string> want, keys;
  const char *xyz[3] = {"X", "Y", "Z"}, *side[2] = {"L", "R"}, *cell[4] = {"FrontLeft", "FrontRight", "RearLeft", "RearRight"};
  const char *bump[2] = {"Left", "Right"}, *head[3] = {"Front", "Middle", "Rear"};
  for (int i = 0; i < 3; i++) want.push_back(P + "InertialSensor/Gyroscope" + xyz[i] + "/Sensor/Value");
  for (int i = 0; i < 3; i++) want.push_back(P + "InertialSensor/Accelerometer" + xyz[i] + "/Sensor/Value");
  for (int i = 0; i < 2; i++) want.push_back(P + "InertialSensor/Angle" + xyz[i] + "/Sensor/Value");
  for (int i = 0; i < 17; i++) want.push_back(P + ACT[i] + "/Position/Sensor/Value");
  for (int i = 0; i < 11; i++) want.push_back(P + ACT[i] + "/ElectricCurrent/Sensor/Value");
  for (int s = 0; s < 2; s++) for (int i = 0; i < 4; i++) want.push_back(P + side[s] + "Foot/FSR/" + cell[i] + "/Sensor/Value");
  for (int s = 0; s < 2; s++) for (int i = 0; i < 2; i++) want.push_back(P + side[s] + "Foot/Bumper/" + bump[i] + "/Sensor/Value");
  for (int i = 0; i < 3; i++) want.push_back(P + "Head/Touch/" + head[i] + "/Sensor/Value");

  slot_.clear();
  std::string missing;
  for (int i = 0; i < (int)want.size(); i++) {
    std::string name[2] = {want[i], want[i]};
    size_t g = name[1].find("Gyroscope"), a = name[1].find("Accelerometer");        // older names
    if (g != std::string::npos) name[1].replace(g, 9, "Gyr");
    if (a != std::string::npos) name[1].replace(a, 13, "Acc");
    bool ok = false;
    for (int k = 0; k < 2 && !ok; k++) {
      try {
        AL::ALValue v = mem_->getData(name[k]);
        ok = v.isFloat() || v.isInt();
        if (ok) { keys.push_back(name[k]); slot_.push_back(i); }
      } catch (const std::exception &) {}
    }
    if (!ok) {
      missing += " " + want[i];
      if (i < 25 || i >= 48) throw ALERROR(getName(), "connect", "missing essential sensor " + want[i]);   // positions, IMU, head
    }
  }
  if (!missing.empty()) { err_ = "| missing:" + missing; ERR << "missing sensors (will be = 0):" << missing << std::endl; }
  fast_.reset(new AL::ALMemoryFastAccess());
  fast_->ConnectToVariables(getParentBroker(), keys, false);
  vals_.assign(keys.size(), 0.f);
  fast_->GetValues(vals_);

  const char *al[2] = {"rlwalkPos", "rlwalkStiff"}, *what[2] = {"/Position/Actuator/Value", "/Hardness/Actuator/Value"};
  for (int k = 0; k < 2; k++) {
    AL::ALValue a;
    a.arraySetSize(2);
    a[0] = std::string(al[k]);
    a[1].arraySetSize(NJ);
    for (int i = 0; i < NJ; i++) a[1][i] = P + joint(i) + what[k];
    dcm_->createAlias(a);
  }
  // All commands prepared in advance: the DCM thread only swaps numbers
  AL::ALValue *c[3] = {&pos_, &stiffOn_, &stiffOff_};
  for (int k = 0; k < 3; k++) {
    AL::ALValue &v = *c[k];
    v.clear();
    v.arraySetSize(6);
    v[0] = std::string(k ? "rlwalkStiff" : "rlwalkPos");
    v[1] = std::string("ClearAll");
    v[2] = std::string("time-separate");
    v[3] = 0;
    v[4].arraySetSize(1);
    v[4][0] = 0;
    v[5].arraySetSize(NJ);
    for (int i = 0; i < NJ; i++) {
      bool ank = i == 5 || i == 6 || i == 10 || i == 11;   // L/R AnklePitch, AnkleRoll in the alias
      float on = i < 12 ? (ank ? kAnk_ : kLeg_) : (i < 18 ? 0.4f : (i < 24 ? 0.5f : 0.3f));   // arms 0.4 (was 0.8): soft enough to take the robot by the arm; trained with arm gain 8-26
      v[5][i].arraySetSize(1);
      v[5][i][0] = k == 0 ? (i >= 18 ? HELDQ[i - 18] : 0.f) : (k == 1 ? on : 0.f);
    }
  }
}

// DCM real-time thread, every 10 ms: no allocation, files or printf
void RLWalk::dcmCallback() {
  try {
    float s[rl::NSENS] = {0.f};
    fast_->GetValues(vals_);
    for (size_t i = 0; i < slot_.size(); i++) s[slot_[i]] = vals_[i];
#ifdef _WIN32
    if (sim() && sim()->valid) { s[2] = sim()->gz; for (int i = 0; i < 11; i++) s[25 + i] = sim()->cur[i]; }
#else
    // NAO V5: GyroscopeZ has the opposite sign to the simulation (robot_data/rlwalk_log_real_robot_2.csv: on W the robot turned right
    // while the gyro said left; yaw rate from the stance leg's HipYawPitch correlates -0.28 with it on the robot, +0.9 in simulation).
    // Uncorrected, the network "corrects" the turn the wrong way and spins the robot. From here on the log has the corrected sign.
    s[2] = -s[2];
#endif
    rl::Out o;
    int now = dcm_->getTime(0);
    core_.tick(s, now, o);
    if (o.stiff == 0) { stiffOff_[4][0] = now; dcm_->setAlias(stiffOff_); }
    if (o.stiff == 1) { stiffOn_[4][0] = now + 500; dcm_->setAlias(stiffOn_); }
    if (o.pos) {
      pos_[4][0] = now + o.ms;
      pos_[5][0][0] = o.q[0];
      for (int i = 0; i < 17; i++) pos_[5][1 + i][0] = o.q[i];
      dcm_->setAlias(pos_);
    }
  } catch (...) {
    core_.limpNow("exception in the DCM thread");
  }
#ifdef _WIN32
  if (sim()) InterlockedIncrement(&sim()->tick);
#endif
}

// ---------------------------------------------------------------- sequence: stand up, walk, finish
void *RLWalk::workerEntry(void *p) {
  RLWalk *w = static_cast<RLWalk *>(p);
  try {
    w->work();
  } catch (const std::exception &e) {
    w->err_ = std::string("| ") + e.what();
    ERR << e.what() << std::endl;
    w->conn_.disconnect();
    w->core_.fail("error");
    w->fallManager(true);
  }
  w->ready_ = false;
  w->busy_ = false;
  return 0;
}

void RLWalk::prepare() {
  AL::ALMotionProxy motion(getParentBroker());
  AL::ALRobotPostureProxy posture(getParentBroker());
  try {
    AL::ALAutonomousLifeProxy life(getParentBroker());
    if (life.getState() != "disabled") { life.setState("disabled"); sleep(2); }
  } catch (const std::exception &e) { LOG << "ALAutonomousLife: " << e.what() << std::endl; }
  if (core_.state() != rl::PREP) return;
  // Already standing (checked after Autonomous Life, which may sit the robot down): no stand-up, only 1 s to the policy start pose.
  // Otherwise: 1) stiffness rises for 2 s in the current position, 2) slow stand-up, 3) 3 s to the start pose
  std::string fam = "Unknown";
  try { fam = posture.getPostureFamily(); } catch (const std::exception &e) { LOG << "ALRobotPosture: " << e.what() << std::endl; }
  bool stood = fam == "Standing" && !upOnly_;
  float pose_s = 3.0f;
  if (stood) {
    std::vector<float> k = motion.getStiffnesses("LLeg"), kr = motion.getStiffnesses("RLeg");
    float m = 0.f; for (size_t i = 0; i < k.size(); i++) m += k[i]; for (size_t i = 0; i < kr.size(); i++) m += kr[i];
    m /= (float)(k.size() + kr.size() ? k.size() + kr.size() : 1);
    LOG << "already standing (" << fam << ", leg stiffness " << m << "): no stand-up" << std::endl;
    motion.stiffnessInterpolation(std::string("Body"), 1.0f, m > 0.5f ? 0.1f : 1.0f);
    pose_s = 1.0f;
  } else {
    motion.stiffnessInterpolation(std::string("Body"), 1.0f, 2.0f);
    if (core_.state() != rl::PREP) return;
    bool up = posture.goToPosture("StandInit", 0.2f);
    if (core_.state() != rl::PREP) return;
    if (!up) throw ALERROR(getName(), "prepare", "could not reach StandInit");
  }
  if (core_.state() != rl::PREP) return;
  core_.standing();
  if (upOnly_) { core_.done("standing, held by ALMotion"); return; }
  float q0[17];
  nao_default_pose(q0);
  std::vector<std::string> names;
  AL::ALValue ang;
  for (int i = 0; i < 17; i++) { names.push_back(ACT[i]); ang.arrayPush(q0[i]); }
  for (int i = 0; i < 8; i++) { names.push_back(HELD[i]); ang.arrayPush(HELDQ[i]); }
  motion.angleInterpolation(names, ang, pose_s, true);
  if (core_.state() != rl::PREP) return;
  motion.setSmartStiffnessEnabled(false);
  usleep(500000);
}

void RLWalk::work() {
  connect();
  batt_ = (float)mem_->getData(P + "Battery/Charge/Sensor/Value");
  if (!dry_ && batt_ < 0.25f) throw ALERROR(getName(), "start", "battery too low for walking");
  resetRemote_ = true;
  while (resetRemote_) usleep(5000);
  if (!dry_) core_.prep();
  ready_ = true;
  conn_ = getParentBroker()->getProxy("DCM")->getModule()->atPostProcess(boost::bind(&RLWalk::dcmCallback, this));
  if (!dry_) {
    try {
      prepare();
    } catch (const std::exception &e) {
      if (core_.state() == rl::PREP) {            // could not stand up: sit down
        err_ = std::string("| ") + e.what();
        ERR << e.what() << std::endl;
        core_.fail("could not stand up");
      }                                           // otherwise: interrupted by a head touch or a fall
    }
  }
  if (core_.state() == rl::DONE) { conn_.disconnect(); return; }          // standUp
  if (core_.state() != rl::FAILED && core_.state() != rl::LIMP) fallManager(false);
  if (core_.state() != rl::FAILED) core_.begin(dry_);
  while (active()) usleep(10000);
  LOG << "end: " << core_.why() << std::endl;
  if (!dry_) {
    AL::ALMotionProxy motion(getParentBroker());
    if (core_.state() == rl::LIMP) {
      motion.setStiffnesses(std::string("Body"), 0.0f);
      sleep(1);
      motion.setStiffnesses(std::string("Body"), 0.0f);
      motion.setSmartStiffnessEnabled(true);
    } else {
      conn_.disconnect();
      motion.setSmartStiffnessEnabled(true);
      motion.rest();
    }
    fallManager(true);                        // after a fall only once the motors have been limp for 1 s: it must not stiffen them
  }
  conn_.disconnect();
  writeLog();
}

// ---------------------------------------------------------------- joystick, temperatures, interrupting the stand-up
void *RLWalk::auxEntry(void *p) { static_cast<RLWalk *>(p)->aux(); return 0; }

void RLWalk::aux() {
  bool killed = false;
  for (int k = 0; !quit_; k++, usleep(10000)) {
    if (resetRemote_) { remote_.reset(); resetRemote_ = false; }
    float c[3];
    bool st = false, joy = remote_.poll(nowS(), c, st);
    rl::State s = core_.state();
    if (remote_.up() && !busy_) LOG << "joystick: " << standUp() << std::endl;
    if (ready_ && active()) {
      static const float zero[3] = {0.f, 0.f, 0.f};
      core_.setCmd(joy ? c : (nowS() - apiT_ < 0.5 ? api_ : zero));     // the client must repeat the velocity (client/nao_remote.py: 20 times/s)
      if (st) core_.stopNow("STOP from the joystick");
    }
    if (s == rl::PREP) killed = false;
    if (s == rl::LIMP && ready_ && !dry_ && !killed) {          // ALMotion may still be executing the stand-up
      killed = true;
      try {
        AL::ALMotionProxy motion(getParentBroker());
        motion.killAll();
        motion.setStiffnesses(std::string("Body"), 0.0f);
      } catch (const std::exception &e) { ERR << e.what() << std::endl; }
    }
    if (k % 10 == 0) {
      const float *u = core_.lastCmd();
      bool mv = fabsf(u[0]) + fabsf(u[1]) + fabsf(u[2]) > 0.f;
      const char *n = active() ? (mv ? "walking" : "standing") : (s == rl::LIMP && !strcmp(core_.why(), "fall") ? "fallen" : "finished");
      remote_.reply(n, u, core_.tilt(), batt_, temp_, core_.latePct());
    }
    if (k % 300 == 0 && ready_) {
      try {
        float t = 0.f;
        for (int i = 0; i < 11; i++) t = std::max(t, (float)mem_->getData(P + ACT[i] + "/Temperature/Sensor/Value"));
        temp_ = t;
        batt_ = (float)mem_->getData(P + "Battery/Charge/Sensor/Value");
        if (t > 78.f) core_.softStop("hot motor");
      } catch (const std::exception &) {}
    }
  }
}

void RLWalk::writeLog() {
  int n = core_.logRows(), m = std::min(n, (int)rl::LOGROWS);
  if (!m) return;
  FILE *f = fopen(LOGFILE, "w");
  if (!f) { ERR << "cannot write " << LOGFILE << std::endl; return; }
  fputs("t,gx,gy,gz,ax,ay,az,angx,angy", f);
  for (int i = 0; i < 17; i++) fprintf(f, ",q_%s", i ? ACT[i] : "HipYawPitch");
  for (int i = 0; i < 11; i++) fprintf(f, ",i_%s", i ? ACT[i] : "HipYawPitch");
  fputs(",fsr_LFL,fsr_LFR,fsr_LRL,fsr_LRR,fsr_RFL,fsr_RFR,fsr_RRL,fsr_RRR,bump_L,bump_R", f);
  for (int i = 0; i < 17; i++) fprintf(f, ",cmd_%s", i ? ACT[i] : "HipYawPitch");
  fputs(",vx,vy,wz,state,step\n", f);
  for (int i = n - m; i < n; i++) {
    const float *L = core_.log() + rl::NLOG * (i % rl::LOGROWS);
    for (int j = 0; j < rl::NLOG; j++) fprintf(f, j ? ",%.5f" : "%.3f", L[j]);
    fputc('\n', f);
  }
  fclose(f);
  LOG << "log: " << LOGFILE << " (" << m << " steps)" << std::endl;
}
