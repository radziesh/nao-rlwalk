// Local NAOqi module "RLWalk": walking policy in the DCM thread (atPostProcess, every 10 ms).
#ifndef RLWALK_H
#define RLWALK_H
#include <pthread.h>
#include <string>
#include <vector>
#include <boost/shared_ptr.hpp>
#include <alcommon/almodule.h>
#include <alvalue/alvalue.h>
#include "core.h"
#include "remote.h"

namespace AL { class ALBroker; class ALMemoryFastAccess; class DCMProxy; class ALMemoryProxy; }

class RLWalk : public AL::ALModule {
public:
  RLWalk(boost::shared_ptr<AL::ALBroker> broker, const std::string &name);
  virtual ~RLWalk();
  std::string start();
  std::string dry();
  std::string stop();
  std::string limp();
  std::string setVelocity(const float &vx, const float &vy, const float &wz);
  std::string standUp();
  std::string setFallManager(const bool &on);
  std::string setGain(const float &g);
  std::string setHeading(const float &k);
  std::string setRollTrim(const float &deg);
  std::string setStiffness(const float &ankle, const float &leg);
  std::string getState();
  std::string selftest();

private:
  static void *workerEntry(void *self);
  static void *auxEntry(void *self);
  std::string launch(bool dry, bool up = false);
  void work();
  void aux();
  void connect();
  void prepare();
  void dcmCallback();
  void writeLog();
  bool active() const;

  rl::Core core_;
  rl::Remote remote_;
  boost::shared_ptr<AL::ALMemoryFastAccess> fast_;
  boost::shared_ptr<AL::DCMProxy> dcm_;
  boost::shared_ptr<AL::ALMemoryProxy> mem_;
  ProcessSignalConnection conn_;
  std::vector<float> vals_;
  std::vector<int> slot_;                 // which sensor goes where (missing = 0)
  AL::ALValue pos_, stiffOn_, stiffOff_;
  pthread_t worker_, aux_;
  pthread_mutex_t mtx_;
  volatile bool busy_, quit_, dry_, joined_, resetRemote_, ready_;
  volatile float batt_, temp_;
  void fallManager(bool on);
  bool upOnly_;                     // only stand up (ALMotion), without the policy
  bool fmOn_, fmOff_;               // keep NAOqi's Fall Manager on while walking; it is switched off right now
  float kAnk_, kLeg_;               // stiffness of the ankles and the rest of the legs (DCM Hardness)
  float api_[3];
  volatile double apiT_;            // when setVelocity was last called: older than 0.5 s = zero velocity
  std::string err_;
};
#endif
