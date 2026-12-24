# Running on a real NAO

Requirements: **NAO V5 (H25) with NAOqi 2.1.4.13**, on the same network as your PC, with ssh access as user `nao`.

**NAO V4 (H25) with NAOqi 2.1.4.13** should also work, but it has not been tested. Start with extra care (low speeds, a hand near the robot).
Check the NAOqi version on the robot's web page (Settings).

## Safety

> [!WARNING]
> **Use at your own risk.** Running this software on a real robot is entirely at your own risk. A walking robot can fall,
> collide with objects, overheat its motors or wear its gears. The author(s) accept **no responsibility or liability for any
> damage to your robot**, to other property or to people, arising from the use of this software, its documentation or the
> prebuilt binaries. See also the warranty disclaimer in [LICENSE](../LICENSE).

- Use a **flat, non-slippery floor**, away from tables and stairs, with a soft mat if you have one. Very slippery floors (polished panels)
  make the feet slide. A thick, soft carpet makes the feet catch on each other. Both make falls more likely.
- **Touching any of the three head buttons makes all motors limp immediately**, and the robot collapses. Use it as the emergency
  stop, preferably with a hand ready to catch the robot.
- A detected fall also makes all motors limp before the impact. The NAOqi **Fall Manager must be switched off** for the policy to work
  properly (see [below](#the-naoqi-fall-manager-switching-it-off-is-required)). Without it, the robot does not move its arms to protect itself when it falls.
- `RLWalk.start` first stands the robot up **slowly** through ALMotion. If the robot already stands, the policy takes over after about 1.6 s.
- Watch the joint temperatures during long sessions (`getState` prints the hottest motor), and let the robot rest when the
  legs get hot.
- Keep the battery above about 30 %. The motors get weaker and the gait less stable on a low battery.

## Installing the module

You can use the prebuilt module `prebuilt/librlwalk.so`, which contains `models/rlwalk.pt`. If you trained your own policy, use the module you built
(see [Building the module](#building-the-module)).

```bash
scp prebuilt/librlwalk.so robot/keys.py robot/phone.py robot/fall_manager.py robot/disable_fall_manager.py nao@<robot>:/home/nao/
ssh nao@<robot>
```

On the robot, register the module once. Add its path to the `[user]` section of `/home/nao/naoqi/preferences/autoload.ini`:

```
[user]
/home/nao/librlwalk.so
```

Then restart NAOqi and check:

```bash
nao restart                     # wait until the robot has finished booting (about 1 min)
qicli call RLWalk.getState      # "ready ..." = the module is loaded
qicli call RLWalk.selftest      # network computation time on the robot's CPU
qicli call RLWalk.dry           # sensors and computation only, no motion: check getState afterwards
```

Then switch off the NAOqi Fall Manager. This is **required**, see [below](#the-naoqi-fall-manager-switching-it-off-is-required):

```bash
python disable_fall_manager.py    # 1st time: saves the consent -> nao restart -> run it again
```

Nothing moves until `RLWalk.start` is called. To update the module later, copy the new `librlwalk.so` over the old
one and run `nao restart`. To uninstall it, remove the line from `autoload.ini`.

## First run

1. After every `nao restart`, run `python disable_fall_manager.py` on the robot.
2. Put the robot on the floor, either sitting (crouching) or standing.
3. On the robot: `python keys.py`, then press **T**. The robot stands up slowly. After a short calibration (1 s, keep it still),
   the policy takes over.
4. Hold **W** to walk forward. **1–5** select the speed (start with 1 = 20 %). Release the key to stop. See
   [remote-control.md](remote-control.md) for all controls (PC, game pad, phone).
5. **X** or space stops the policy. The robot brings its feet together, stands for 2 s, sits down and turns the motors off.

If the robot leans or drifts noticeably, check its joint calibration first. The module compensates small sideways leans
automatically (see `setRollTrim` below).

## Module API (NAOqi module `RLWalk`)

Call these from `qicli call RLWalk.<method> [args]`, Choregraphe Python boxes, or any NAOqi client.

| Method | Description |
|---|---|
| `start()` | Stand up if needed, then run the policy. If the robot already stands, the policy starts at once (about 1 s to its start pose). |
| `stop()` | Feet together, 2 s standing, sit down, motors off. |
| `limp()` | Release all motors immediately (the robot collapses). |
| `standUp()` | Only stand up through ALMotion / ALRobotPosture, also from the floor; the policy does not start. |
| `dry()` | Sensors and computation only, no motion (diagnostics). |
| `setVelocity(vx, vy, wz)` | Walking velocity: vx −0.12…0.30 m/s, vy −0.07…0.07 m/s (+ = left), wz −0.6…0.6 rad/s (+ = left). Repeat at least every 0.5 s, or the robot stops walking. Ignored while a UDP joystick is in control. |
| `getState()` | State, number of steps, late DCM cycles, tilt, weight from the FSRs, gyro bias, IMU offsets, roll trim, Fall Manager, battery, hottest joint. |
| `selftest()` | Network computation time on this CPU. |
| `setHeading(k)` | Heading hold while walking without Q/E: `wz = −k·yaw`, at most 0.2 rad/s. 0 = off, default 2. |
| `setRollTrim(deg)` | Ankle-roll trim against joint offsets: −2.5…2.5°, + = more weight to the left. **99 = automatic** (default): adapted while standing calmly, plus a walking trim. |
| `setFallManager(on)` | NAOqi Fall Manager while the policy runs: `true` (default) stays on; `false` = off from the next start, on again at the end. Needs consent (below). |
| `setStiffness(ankle, leg)` | Diagnostics: stiffness of the ankles and of hips/knees, 0.3–1, from the next start. Normally 1, 1. |
| `setGain(g)` | Diagnostics: policy share 0–1 (0 = hold the start pose through the DCM), from the next start. Normally 1. |

## The log

At the end of every run, `/home/nao/rlwalk_log.csv` holds the last 5 minutes at 10 ms resolution (see
[architecture.md › Log](architecture.md#log)). Copy it to your PC with `scp nao@<robot>:/home/nao/rlwalk_log.csv .` and
look at it with pandas or a spreadsheet. The column `wz` is the turn rate actually used, including the heading hold, and `state` is the
module state (4 = running, 7 = limp).

## The NAOqi Fall Manager: switching it off is required

**Switch the Fall Manager off before using the policy.** NAOqi's Fall Manager releases the motors and moves the arms into a
protective pose as soon as the centre of mass leaves the support area. It reacts too early: it often fires while the
policy is still catching a push or a slip with a step and **would have kept its balance**, and then the robot falls for
real. RLWalk has its own fall detection, which makes all motors limp only when a fall is certain. It is tuned so that it does not cut off
a recovery (see [architecture.md](architecture.md#fall-detection-any-rule--all-motors-limp-in-the-same-10-ms-cycle)).

```bash
python disable_fall_manager.py            # on the robot
```

The script does two things:

1. It gives the consent `ENABLE_DEACTIVATION_OF_FALL_MANAGER` in `~/.config/naoqi/ALMotion.xml`. This is the same as "I understand the
   risks" on the robot's web page. NAOqi reads it only at start, so the first time the script asks you to run `nao restart` and then run it again.
2. It calls `RLWalk.setFallManager false`. From the next `RLWalk.start`, RLWalk turns the Fall Manager off while the policy runs and
   **on again when the policy ends** (stop, limp, or after a fall once the motors have been limp for 1 s). The module
   forgets this setting when NAOqi restarts, so **run the script after every `nao restart`**, or put it in a start-up script.

`getState` shows whether the Fall Manager is on. If it says "the Fall Manager stays on (no consent)", step 1 has not taken
effect yet (`nao restart`). To go back to the NAOqi default: `python disable_fall_manager.py --enable`. To withdraw the
consent as well: `python fall_manager.py deny` and `nao restart`.

Keep in mind that with the Fall Manager off, a falling robot does not put its arms out. RLWalk releases the motors, so the
robot collapses softly instead of hitting the floor while stiff, but use a soft floor while you get to know the robot.

## Building the module

Building is done on Windows with clang/lld from the `ziglang` pip package, so no Linux machine is needed.

### 1. Prepare the toolchain (once)

You need three things.

**a) The NAOqi C++ SDK 2.1.4.13 for Linux 64** (`naoqi-sdk-2.1.4.13-linux64.tar.gz`, from Aldebaran/SoftBank Robotics). Only its
headers are used.

**b) Your robot's shared libraries.** Run this on the PC (Git Bash or WSL). It collects the needed libraries from the robot into
`robot_libs.tar.gz`:

```bash
ssh nao@<robot> 'for n in libalcommon.so libalerror.so libalmemoryfastaccess.so libalparammanager.so libalproxies.so \
  libalserial.so libalsoap.so libalthread.so libalvalue.so libqi.so libqimessaging.so libqitype.so librttools.so \
  libboost_chrono.so.1.55.0 libboost_date_time.so.1.55.0 libboost_filesystem.so.1.55.0 libboost_locale.so.1.55.0 \
  libboost_program_options.so.1.55.0 libboost_regex.so.1.55.0 libboost_signals.so.1.55.0 libboost_system.so.1.55.0 \
  libboost_thread.so.1.55.0 libc.so.6 libm.so.6 libpthread.so.0 libdl.so.2 librt.so.1 libgcc_s.so.1 libstdc++.so.6; do
  f=$(find -L /lib /usr/lib -name "$n" 2>/dev/null | head -n 1); if [ -n "$f" ]; then echo "$f"; else echo "MISSING $n" >&2; fi;
done | tar czhf - -T -' > robot_libs.tar.gz
```

If a library is reported missing, find it on the robot with `find / -name 'libname*' 2>/dev/null` and add it to the archive yourself.
The names above are the SONAMEs the module links against.

**c) Debian 6 i386 headers and start files** (glibc 2.11, libstdc++ 4.4). The script downloads them from archive.debian.org.

```bat
python robot/make_toolchain.py --sdk path\to\naoqi-sdk-2.1.4.13-linux64.tar.gz --robot-libs robot_libs.tar.gz
```

The result is `toolchain/nao/` (git-ignored, about 170 MB). Another location can be given with `--toolchain DIR` or the
`NAO_TOOLCHAIN` environment variable.

### 2. Build

```bat
python robot/build_robot.py models/rlwalk.pt          :: or runs/<name>/model.pt
```

This exports the network into `build/robot/policy_weights.h`, compiles the module for the Atom (`-march=bonnell`, i686,
glibc 2.11 / libstdc++ 6.0.14 ABI) and links it against the robot's own libraries. Finally it checks that **every undefined
symbol and every symbol version exists in the robot's libraries**. The output is `build/robot/librlwalk.so`, which you install as
described above.

`rlwalk/CMakeLists.txt` and `qiproject.xml` are kept for those who prefer the official qiBuild cross-toolchain
(`ctc-linux32-atom-2.1.4.13`). The `build_robot.py` route above is the one that was used and tested.
