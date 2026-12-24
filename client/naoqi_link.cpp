// Link between client/nao_remote.py and the RLWalk module on the robot, over NAOqi (port 9559), NAOqi SDK 2.1.4 win32.
// Usage: naoqi_link.exe <robot address> [port]. Reads commands from stdin, one per line, and answers one line each:
//   v <vx> <vy> <wz>   RLWalk.setVelocity (the module stops the robot if no velocity arrives for 0.5 s)
//   c <method>         RLWalk.<method>() without arguments, e.g. start, stop, standUp, getState
// Answer: "R <text>" or "E <error>". The first line is "R connected" or "E <why>"; after an error the next command reconnects.
#include <iostream>
#include <string>
#include <sstream>
#include <boost/shared_ptr.hpp>
#include <alcommon/alproxy.h>

static std::string flat(std::string s) {
  for (size_t i = 0; i < s.size(); i++) if (s[i] == '\n' || s[i] == '\r' || s[i] == '\t') s[i] = ' ';
  return s;
}

int main(int argc, char **argv) {
  if (argc < 2) { std::cout << "E usage: naoqi_link <address> [port]" << std::endl; return 1; }
  std::string ip = argv[1];
  int port = argc > 2 ? atoi(argv[2]) : 9559;
  boost::shared_ptr<AL::ALProxy> p;
  bool first = true;
  std::string line;
  for (;;) {
    if (!p) {
      try { p.reset(new AL::ALProxy("RLWalk", ip, port)); if (first) std::cout << "R connected" << std::endl; }
      catch (const std::exception &e) { p.reset(); if (first) std::cout << "E " << flat(e.what()) << std::endl; }
      first = false;
    }
    if (!std::getline(std::cin, line)) break;
    std::istringstream in(line);
    std::string op;
    in >> op;
    if (!p) { try { p.reset(new AL::ALProxy("RLWalk", ip, port)); } catch (const std::exception &e) { std::cout << "E " << flat(e.what()) << std::endl; continue; } }
    try {
      if (op == "v") {
        float a = 0.f, b = 0.f, c = 0.f;
        in >> a >> b >> c;
        std::cout << "R " << flat(p->call<std::string>("setVelocity", a, b, c)) << std::endl;
      } else if (op == "c") {
        std::string m;
        in >> m;
        std::cout << "R " << flat(p->call<std::string>(m)) << std::endl;
      } else std::cout << "E unknown command" << std::endl;
    } catch (const std::exception &e) { p.reset(); std::cout << "E " << flat(e.what()) << std::endl; }
  }
  return 0;
}
