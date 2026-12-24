// Velocity receiver for robot/keys.py and the phone page (UDP 17005). Protocol described in webots/controllers/nao_rl/remote.py.
#ifndef RLWALK_REMOTE_H
#define RLWALK_REMOTE_H
#include <netinet/in.h>

namespace rl {
class Remote {
public:
  Remote();
  ~Remote();
  bool ok() const { return fd_ >= 0; }
  void reset();                                        // new start: forget STOP and the address
  bool up() { bool u = up_; up_ = false; return u; }   // the stand-up button was pressed since the last call
  bool poll(double now, float cmd[3], bool &stop);     // true if the joystick has been heard since the start
  void reply(const char *state, const float cmd[3], float tilt, float batt, float temp, float late);
private:
  int fd_;
  bool has_, stop_, up_, upHeld_;
  long long seq_;
  double last_;
  float cmd_[3];
  sockaddr_in peer_;
};
}
#endif
