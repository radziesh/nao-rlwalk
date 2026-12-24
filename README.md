# nao-rlwalk: reinforcement-learning walking for the NAO V5 robot

A walking and balancing controller for the **NAO V5 (H25) humanoid with NAOqi 2.1.4**. It is trained with reinforcement
learning in MuJoCo and runs **on the robot itself**, as a native NAOqi module that drives the joints through the DCM every
10 ms. The neural network is plain C and runs on the robot's 1.6 GHz Atom CPU next to all the standard NAOqi services.

[![NAO V5 walking through the Webots obstacle course with real NAOqi 2.1.4 and the RLWalk module](docs/media/demo.gif)](docs/media/demo.mp4)

*The Webots obstacle course (steps, slats, ramp, blocks, slalom) with the real NAOqi 2.1.4 running the RLWalk module,
steered from the keyboard. The GIF plays at 2× speed. Click it for the full video ([docs/media/demo.mp4](docs/media/demo.mp4)), which was recorded during development.*

What the controller does:

- **Velocity walking**: forward and backward, sideways, turning in place, and curves (W+Q/E), each axis at 20–100 %.
  You steer it from the keyboard, an on-screen joystick, a game pad, a Pelco-D joystick or a phone.
- **Push recovery**: light pushes are absorbed softly. Stronger ones are caught with a step. When it is calm again, the robot returns smoothly to a
  symmetric, upright stance with flat feet, without any repositioning steps.
- **Safety first**: touching the head or a detected fall makes all motors go limp within the same 10 ms DCM cycle. Losing
  the connection makes the robot stop walking within 0.5 s and keep its balance. Joint ranges and limb collisions are respected.
- **Sim-to-real**: the motor model (gearbox friction, back-EMF, command lag, compliance) was identified from
  measurements on a real robot. Training randomises the model widely around those values, including the "shaky"
  behaviour of a worn robot. The C policy is verified against the training environment bit for bit (to 1e-6 rad).
- **Two simulators for testing**: MuJoCo (fast CPU tests of the exact C code) and Webots, both with and without
  the **real NAOqi 2.1.4 running the real module**, so Choregraphe and all the remote controls can connect to a simulated robot.

| | |
|---|---|
| Robot | NAO V5 / H25, NAOqi 2.1.4.13 (NAO V4 H25 with the same NAOqi should work, untested) |
| Policy | MLP 474 → 384 → 192 → 96 → 17 (6 frames of 79 observations), 50 Hz, computed inside the DCM cycle on the Atom Z530 (`RLWalk.selftest` prints the time) |
| Joints driven | 11 leg joints (`HipYawPitch` is one motor shared by both legs) + 6 arm joints; head, wrists and hands are held |
| Speeds | forward up to 0.30 m/s (commanded), backward 0.12 m/s, sideways 0.07 m/s, turning 0.6 rad/s |
| Training | Windows 11, Python 3.12, mujoco-warp on one NVIDIA GPU (RTX 5070: 30–40 PPO iterations per minute) |

## Quick start

There are three ways to use the project, from the easiest to the most work.

1. **Run the ready-made module on your NAO.** Copy `prebuilt/librlwalk.so` to the robot, add one line to `autoload.ini`,
   restart NAOqi and use `robot/keys.py` or the phone page. No GPU and no SDK needed. See **[docs/robot.md](docs/robot.md)**.
2. **Watch it in Webots.** Install Python and Webots R2027a, then run `python webots/make.py` and
   `python webots/deploy.py models/rlwalk.pt`. Open `webots/worlds/nao_flat.wbt` and steer with W/S/A/D/Q/E. See **[docs/webots.md](docs/webots.md)**.
3. **Train your own policy**, for example fine-tuned to your robot's motors. See **[docs/training.md](docs/training.md)**.

```bat
git clone https://github.com/radziesh/nao-rlwalk.git
cd nao-rlwalk
py -3.12 -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python -m nao.export models/rlwalk.pt rlwalk     :: builds build/rlwalk/policy.dll from the trained network
python tests/test_wsadqe.py build/rlwalk/policy.dll
```

## Documentation

| Document | Contents |
|---|---|
| [docs/installation.md](docs/installation.md) | What to install for each use case (Python, GPU, Webots, NAOqi SDKs, compilers) |
| [docs/architecture.md](docs/architecture.md) | How it works: policy inputs and outputs, standing/walking logic, the module, timing, safety |
| [docs/robot.md](docs/robot.md) | Installing and running on a real NAO; building the module; the toolchain; module API; logs |
| [docs/remote-control.md](docs/remote-control.md) | Keyboard on the robot, PC remote (keyboard, joystick, game pad, Pelco-D), phone page, Choregraphe project |
| [docs/webots.md](docs/webots.md) | Webots worlds, keys, the NAOqi-in-Webots setup, headless tests |
| [docs/training.md](docs/training.md) | Training environment, domain randomisation, rewards, PPO, fine-tuning, exporting |
| [docs/testing.md](docs/testing.md) | Every test script and what a good result looks like |
| [docs/identification.md](docs/identification.md) | Measuring your own robot and fitting the motor model |
| [docs/troubleshooting.md](docs/troubleshooting.md) | Common problems and their fixes |
| [docs/third-party.md](docs/third-party.md) | What comes from elsewhere and where to get it |

## Repository layout

```
nao/            training: MuJoCo model, environment (mujoco-warp), PPO, export to C, motor model and its identification
robot/          runs on / for the robot: the C policy, module build, toolchain preparation, keyboard, phone page, measurements
rlwalk/         the NAOqi C++ module RLWalk (state machine, safety, DCM I/O, logging) - the same core.cpp is used by the simulators
choregraphe/    Choregraphe project: phone remote + Fall Manager off (.crg and unpacked)
client/         PC remote control (Windows): keyboard, on-screen pad + side bar + buttons (like the phone), game pad, Pelco-D
webots/         world and robot generator, controllers, NAOqi 2.1.4 simulator bridge
tests/          MuJoCo and Webots tests of the exact C/C++ code that runs on the robot
models/         rlwalk.pt - the trained policy (PyTorch checkpoint)
prebuilt/       librlwalk.so - the RLWalk module with that policy built in, ready for NAOqi 2.1.4.13
docs/           documentation
```

## Safety

> [!WARNING]
> **Use at your own risk.** Running this software on a real robot is entirely at your own risk. A walking robot can fall,
> collide with objects, overheat its motors or wear its gears. The author(s) accept **no responsibility or liability for any
> damage to your robot**, to other property or to people, arising from the use of this software, its documentation or the
> prebuilt binaries. See also the warranty disclaimer in [LICENSE](LICENSE).

A walking robot can fall and get damaged. Read **[docs/robot.md#safety](docs/robot.md#safety)** before the first run on a
real NAO. Start on a soft, non-slippery floor, keep a hand near the robot, and remember that **touching the head makes all motors go limp**.
The NAOqi Fall Manager **must be switched off** with `robot/disable_fall_manager.py`: it reacts too early and often releases the motors
while the policy could still keep its balance. RLWalk's own fall detection takes over (see [docs/robot.md](docs/robot.md#the-naoqi-fall-manager-switching-it-off-is-required)).

## Status and limitations

- Tested extensively in simulation and on one real NAO V5 H25 (NAOqi 2.1.4.13).
- **NAO V4 H25 with NAOqi 2.1.4.13 should also work**, because it has the same software, the same joints and a very similar build, but it **has not been tested**.
  Start carefully, and expect that fine-tuning on a V4 motor model may be needed.
- NAO V6 and other NAOqi versions are not supported: the module uses the NAOqi 2.1 C++ API.
- Pushes: in simulation a standing robot survives about 85 % of 3 Ns pushes and 30 % of 4 Ns pushes from random
  directions, and while walking about 80 % of 2 Ns pushes. In Webots a 2.5 Ns push from behind usually makes the robot fall, because the feet roll onto the toes.
- Turning while side-stepping at full speed is limited by the module: with a strong Q/E the side speed is reduced, so that
  |vy|/0.07 + |wz|/0.6 stays at or below 1.7.
- Every robot is a little different (joint offsets, worn gears). The module trims the sideways lean automatically, and
  [docs/identification.md](docs/identification.md) explains how to fit the motor model to your own robot and fine-tune.

## License

The code in this repository is released under the MIT License (see [LICENSE](LICENSE)). The NAOqi SDKs, the NAO meshes,
the Webots protos and the Debian packages are third-party components that you download yourself. See [docs/third-party.md](docs/third-party.md).
