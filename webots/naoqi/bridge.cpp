// Bridge: simulated NAOqi 2.1.4 (hal + naoqi-bin from simulator-sdk) <-> physics in Webots or MuJoCo, UDP 127.0.0.1:17011.
// Replaces the naoqisim controller, which needs the 32-bit Webots library.
// Packet to the bridge: 46 floats: q23, gyro3, acc3, angle2, FSR8, bumpers4, head3.  Reply: target23, stiffness23.
#include <winsock2.h>
#include <windows.h>
#include <iostream>
#include <string>
#include <vector>
#include <alproxies/almemoryproxy.h>
#include <qi/application.hpp>
#include <alnaosim/alnaosim.h>
#include <alrobotmodel/alrobotmodel.h>
#include <alsimutils/sim_launcher.h>

static const char *J[23] = {"LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll", "RHipRoll", "RHipPitch",
  "RKneePitch", "RAnklePitch", "RAnkleRoll", "LShoulderPitch", "LShoulderRoll", "LElbowRoll", "RShoulderPitch", "RShoulderRoll", "RElbowRoll",
  "HeadYaw", "HeadPitch", "LElbowYaw", "RElbowYaw", "LWristYaw", "RWristYaw"};
static Sim::Model *model; static Sim::HALInterface *hal;
static const Sim::AngleActuator *act[23]; static const Sim::AngleSensor *sen[23];
static std::vector<const Sim::FSRSensor *> fsr; static std::vector<const Sim::BumperSensor *> bump; static std::vector<const Sim::TactileSensor *> touch;
static std::vector<const Sim::InertialSensor *> imu;

static volatile float stiff[23]; static int port = 9559;
// hal->fetchAngleActuatorStiffness() in this SDK ends with a memory error, so the stiffness is read from ALMemory
static DWORD WINAPI stiffThread(void *) {
  std::vector<std::string> k;
  for (int i = 0; i < 23; i++) k.push_back(std::string("Device/SubDeviceList/") + J[i] + "/Hardness/Actuator/Value");
  for (;;) {
    try {
      AL::ALMemoryProxy m("127.0.0.1", port);
      std::cout << "stiffness: connected to ALMemory" << std::endl;
      for (;;) { AL::ALValue v = m.getListData(k); for (int i = 0; i < 23; i++) if (v[i].isFloat() || v[i].isInt()) stiff[i] = (float)v[i]; Sleep(8); }
    } catch (const std::exception &) { Sleep(1000); }
  }
}

static int slot(const std::string &n) {          // LFoot/FSR/FrontLeft... -> 0..7
  int k = n[0] == 'R' ? 4 : 0;
  if (n.find("Rear") != std::string::npos) k += 2;
  if (n.find("Right") != std::string::npos) k += 1;
  return k;
}
static void feed(const float *s) {
  for (int i = 0; i < 23; i++) if (sen[i]) hal->sendAngleSensorValue(sen[i], s[i]);
  const Sim::AngleSensor *r = model->angleSensor("RHipYawPitch");
  if (r) hal->sendAngleSensorValue(r, s[0]);
  std::vector<float> v(7);
  v[0] = s[29]; v[1] = s[30]; v[2] = s[26]; v[3] = s[27]; v[4] = s[28]; v[5] = s[23]; v[6] = s[24];
  for (size_t i = 0; i < imu.size(); i++) hal->sendInertialSensorValues(imu[i], v);
  for (size_t i = 0; i < fsr.size(); i++) hal->sendFSRSensorValue(fsr[i], s[31 + slot(fsr[i]->name())]);
  for (size_t i = 0; i < bump.size(); i++) { const std::string &n = bump[i]->name(); hal->sendBumperSensorValue(bump[i], s[39 + (n[0] == 'R' ? 2 : 0) + (n.find("Right") != std::string::npos)]); }
  for (size_t i = 0; i < touch.size(); i++) {
    const std::string &n = touch[i]->name();
    if (n.find("Head") == std::string::npos) continue;
    hal->sendTactileSensorValue(touch[i], s[43 + (n.find("Middle") != std::string::npos ? 1 : n.find("Rear") != std::string::npos ? 2 : 0)]);
  }
  std::vector<const Sim::CoupledActuator *> c = model->coupledActuators();
  for (size_t i = 0; i < c.size(); i++) { const Sim::CoupledSensor *k = model->coupledSensor(c[i]->name()); float x = hal->fetchCoupledActuatorValue(c[i]); if (k) hal->sendCoupledSensorValue(k, x == x ? x : 0.f); }
}
static void init() { float s[46] = {0}; s[28] = 9.81f; for (int i = 31; i < 39; i++) s[i] = 0.67f; feed(s); }

int main(int argc, char **argv) {
  qi::Application app(argc, argv);
  std::string sdk = argc > 1 ? argv[1] : "sdk";
  port = argc > 2 ? atoi(argv[2]) : 9559;
  Sim::SimLauncher launcher;
  try {
    model = new Sim::Model(sdk + "/share/alrobotmodel/models/NAOH25V50.xml");
    for (int i = 0; i < 23; i++) { act[i] = model->angleActuator(J[i]); sen[i] = model->angleSensor(J[i]); if (!act[i]) std::cout << "missing motor " << J[i] << std::endl; }
    fsr = model->fsrSensors(); bump = model->bumperSensors(); touch = model->tactileSensors(); imu = model->inertialSensors();
    for (size_t i = 0; i < fsr.size(); i++) std::cout << "FSR " << fsr[i]->name() << " -> " << slot(fsr[i]->name()) << std::endl;
    for (size_t i = 0; i < touch.size(); i++) std::cout << "touch " << touch[i]->name() << std::endl;
    hal = new Sim::HALInterface(model, port);
    if (!launcher.launch(model, port, sdk, std::vector<std::string>(), init)) { std::cerr << "NAOqi did not start" << std::endl; return 1; }
  } catch (const std::exception &e) { std::cerr << e.what() << std::endl; return 1; }
  SOCKET s = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a; memset(&a, 0, sizeof a); a.sin_family = AF_INET; a.sin_port = htons(17011); a.sin_addr.s_addr = inet_addr("127.0.0.1");
  if (bind(s, (sockaddr *)&a, sizeof a)) { std::cerr << "port 17011 busy" << std::endl; return 1; }
  CreateThread(0, 0, stiffThread, 0, 0, 0);
  std::cout << "BRIDGE READY" << std::endl;
  for (;;) {
    float in[46], out[46]; sockaddr_in from; int fl = sizeof from;
    int n = recvfrom(s, (char *)in, sizeof in, 0, (sockaddr *)&from, &fl);
    if (n == 4 && !memcmp(in, "stop", 4)) { std::cout << "end" << std::endl; break; }
    if (n != sizeof in) { if (n > 0) std::cout << "bad packet " << n << std::endl; continue; }
    feed(in);
    for (int i = 0; i < 23; i++) {
 out[i] = act[i] ? hal->fetchAngleActuatorValue(act[i]) : 0.f; out[23 + i] = stiff[i]; }
    sendto(s, (char *)out, sizeof out, 0, (sockaddr *)&from, fl);
  }
  launcher.stop(port);
  return 0;
}
