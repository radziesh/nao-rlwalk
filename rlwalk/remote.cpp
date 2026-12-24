#include "remote.h"
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

namespace rl {

static const float LO[3] = {-0.12f, -0.07f, -0.6f}, HI[3] = {0.30f, 0.07f, 0.6f};

Remote::Remote() {
  fd_ = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a;
  memset(&a, 0, sizeof a);
  a.sin_family = AF_INET;
  a.sin_port = htons(17005);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (fd_ >= 0 && bind(fd_, (sockaddr *)&a, sizeof a) != 0) { close(fd_); fd_ = -1; }
  if (fd_ >= 0) { fcntl(fd_, F_SETFL, O_NONBLOCK); fcntl(fd_, F_SETFD, FD_CLOEXEC); }
  reset();
}

Remote::~Remote() { if (fd_ >= 0) close(fd_); }

void Remote::reset() { has_ = stop_ = up_ = upHeld_ = false; seq_ = -1; last_ = -1e9; cmd_[0] = cmd_[1] = cmd_[2] = 0.f; }

bool Remote::poll(double now, float cmd[3], bool &stop) {
  for (int k = 0; fd_ >= 0 && k < 50; k++) {
    char b[256];
    sockaddr_in from;
    socklen_t fl = sizeof from;
    int n = recvfrom(fd_, b, sizeof b - 1, 0, (sockaddr *)&from, &fl);
    if (n <= 0) break;
    b[n] = 0;
    long long seq;
    float v[3];
    int st;
    if (sscanf(b, "NRL1 %lld %f %f %f %d", &seq, &v[0], &v[1], &v[2], &st) != 5) continue;
    if (!(v[0] > -10.f && v[0] < 10.f && v[1] > -10.f && v[1] < 10.f && v[2] > -10.f && v[2] < 10.f)) continue;
    if (has_ && from.sin_addr.s_addr != peer_.sin_addr.s_addr) continue;
    if (st == 1) stop_ = true;
    if (st == 2 && !upHeld_) up_ = true;
    upHeld_ = st == 2;
    if (seq > seq_) {
      peer_ = from; has_ = true; seq_ = seq; last_ = now;
      for (int i = 0; i < 3; i++) cmd_[i] = v[i] < LO[i] ? LO[i] : (v[i] > HI[i] ? HI[i] : v[i]);
    }
  }
  if (now - last_ > 0.5) cmd_[0] = cmd_[1] = cmd_[2] = 0.f;
  for (int i = 0; i < 3; i++) cmd[i] = cmd_[i];
  stop = stop_;
  return has_;
}

void Remote::reply(const char *state, const float c[3], float tilt, float batt, float temp, float late) {
  if (!has_ || fd_ < 0) return;
  char b[200];
  int n = snprintf(b, sizeof b, "NRL1 %s %.3f %.3f %.3f %.1f %.2f %.0f %.1f", state, c[0], c[1], c[2], tilt, batt, temp, late);
  if (n > 0 && n < (int)sizeof b) sendto(fd_, b, n, 0, (sockaddr *)&peer_, sizeof peer_);
}

}
