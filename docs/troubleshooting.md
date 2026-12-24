# Troubleshooting

## On the robot

| Problem | Cause / fix |
|---|---|
| `qicli call RLWalk.getState` → service not found | The module is not loaded. Check the path in `/home/nao/naoqi/preferences/autoload.ini` (`[user]` section) and look for `RLWalk` errors in `/var/log/naoqi/` or `naoqi.log`. The module must be built for NAOqi **2.1.4.13**. |
| `start` returns an error / "could not stand up" | ALMotion could not reach a standing posture: the robot is lying in an odd position, the motors are hot, or the battery is low. Put it in a crouch and try again. |
| The motors go limp right after start | The head was touched, or a fall was detected (`getState` gives the reason). A strongly mis-calibrated IMU can also look like a fall: check the angle offsets in `getState`. |
| Robot leans on one leg / drifts sideways | Joint offsets. Keep `setRollTrim 99` (automatic). If it is at the ±2.5° limit, recalibrate the joints. |
| Walking W is not straight | Increase the heading hold (`setHeading 3`) or check the foot load balance in the log. Also try a different floor: very slippery floors make the feet slide. |
| Feet catch on each other on carpet | Thick, soft carpets are the hardest case. Use a lower speed or a harder floor. |
| It stands stiff and does not react to a light push | Expected only with older module builds. The current one hands control back to the policy from 0.25 rad/s or 5.7° of tilt. |
| The motors go limp during a recovery step / the arms go into the protective pose | The NAOqi Fall Manager is still on. Run `python disable_fall_manager.py` (after every `nao restart`), see [robot.md](robot.md#the-naoqi-fall-manager-switching-it-off-is-required). |
| Phone page does not load | `phone.py` is not running (`ps | grep phone`), or the phone is on another network. The port is 8090. |
| Joystick does nothing | UDP 17005 is blocked, or another sender was first (the module listens to the first IP address that sends). Restart the module with `nao restart`. |

## Building

| Problem | Cause / fix |
|---|---|
| `no robot toolchain in ...` | Run `robot/make_toolchain.py` first, or pass `--toolchain`. |
| `CHECK FAILED` with missing symbols | The `.so` uses something your robot's libraries do not have. Make sure `robot_libs.tar.gz` came from **your** robot and that the SDK is 2.1.4.13. |
| `make_toolchain.py`: not found among the robot libraries | The ssh collection command printed `MISSING ...`. Find that file on the robot (`find / -name 'libxyz*'`) and add it. |
| `vcvars32.bat` not found | VC++ 2010 is not installed, or is installed elsewhere. Edit `webots/naoqi/build.bat` and `client/build_link.bat`. |

## Simulation and training

| Problem | Cause / fix |
|---|---|
| Webots: "controller crashed" / Python not found | Run `python webots/make.py` again after creating `.venv` (it writes the interpreter path into `runtime.ini`). |
| Webots NAOqi world never says "NAOqi ready" | Another NAOqi world or Choregraphe's virtual robot is using port 9559, or the SDK is not in `webots/naoqi/sdk`. |
| `deploy.py` fails copying a DLL | Webots with a NAOqi world is still running. Close it first. |
| The robot in Webots walks worse than usual | Something heavy is running in parallel, such as training. Real-time NAOqi worlds are sensitive to CPU load. |
| CUDA out of memory in training | Use `--envs 2048`. |
| `test_c.py` reports large differences | You changed `nao/env.py` or `nao/config.py` and `robot/nao_policy.c` no longer matches. Keep both in step. |
