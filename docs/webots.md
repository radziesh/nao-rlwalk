# Webots

Webots R2027a is used as an independent second simulator. It uses a different physics engine and contact model from training, so a
policy that works here is less likely to be overfitted to MuJoCo. There are two kinds of worlds:

- `nao_<name>.wbt`: the Webots controller runs **the same C++ core and C policy as the robot module** (`rlwalk/core.cpp`
  + `robot/nao_policy.c`, as `build/webots/core.dll`), without NAOqi.
- `nao_<name>_naoqi.wbt`: the **real NAOqi 2.1.4** (PC simulator build) runs with the **real RLWalk module**. Webots provides the physics
  through a bridge. Choregraphe, `client/nao_remote.py` and `qicli` connect to `127.0.0.1:9559` as if it were a robot.

## Setup

```bat
python webots/make.py                        :: downloads the official NAO protos once, writes protos/ and worlds/
python webots/deploy.py models/rlwalk.pt     :: installs the policy (+ --module: rebuilds the NAOqi bridge and module)
```

Run `deploy.py` with **Webots closed**: NAOqi keeps the DLLs open. The `*_naoqi` worlds additionally need the NAOqi simulator SDK
and VC++ 2010 (see [installation.md](installation.md#3-naoqi-inside-webots-optional)).

## Worlds

| World | Contents |
|---|---|
| `flat` | flat floor |
| `shaky` | flat floor (same robot as the others; kept as a named reference world) |
| `resonance` | the robot variant that rocks most after a push (pessimistic) |
| `ramp15` | 15° ramp: up, top, down |
| `uneven5` | blocks up to 5 cm |
| `carpet` | 1 cm carpet |
| `slippery` | very slippery floor: foot friction 0.25 (normal 0.75) |
| `obstacles` | obstacle course: 2/4 cm steps and slats, a 10° ramp, 3 cm blocks, carpet, a slalom and boxes |

Every world except `resonance` uses the most realistic robot model. The robot is a NAO V5 (blue) with:

- a 3-axis gyroscope and 4 pressure sensors per foot,
- collisions between its own limbs,
- motor damping and gearbox friction (legs from the identified model, other joints estimated),
- the same joint ranges as the real robot.

## Keys (click the 3D view first)

| Key | Action |
|---|---|
| hold W/S, A/D, Q/E | walk, two at once = curve; 1–5 = speed 20–100 % |
| P / O | 1.5 / 3 Ns push from a random side |
| arrows | 3 Ns push from that side (up = from behind, down = from the front); Shift + arrow = 4.5 Ns, Ctrl + arrow = 1.5 Ns |
| L | hand pressure |
| H | head touch (motors limp, as on the robot) |
| R | restart |
| J / K, I / M, C | shift the centre of mass 0.5 cm left/right, forward/back, back to the middle (a robot heavier on one side) |

In the `*_naoqi` worlds, wait for "NAOqi ready" in the console (about 20 s), then press **T** to stand up and start, and **X** to stop.
Run only one NAOqi world at a time, because they share ports. In the NAOqi worlds you can also drive with `client/nao_remote.py 127.0.0.1`.

Controller arguments are set in the world file (`controllerArgs`). `--delay MS` (NAOqi worlds, default 15) is the extra motor
delay, so the command-to-ankle delay in the module log matches the robot's 55–65 ms. `--com dx,dy` sets a centre-of-mass shift in metres.

## Notes

- The simulated NAOqi has no motor currents and no yaw gyroscope, and it sometimes stalls for 0.1–0.4 s. Webots therefore
  sends these sensors to the module and waits during a stall (shared memory `rlwalk_sim`). The picture may freeze briefly.
- Running Webots in real time next to a GPU training run adds delays, and the robot then behaves worse than it really does. Test with
  nothing heavy running in the background.
- In Webots, a push from behind stronger than about 2.5 Ns usually makes the robot fall, because the feet roll onto the toes. MuJoCo and the
  real robot keep the heels down longer. It is a known difference between the contact models.

## Headless tests

```bat
python tests/test_webots.py step                         :: response of the Webots model to an ankle step vs the reference simulation
python tests/test_webots.py nao_flat nao_resonance       :: WSADQE + light pushes with the robot's C++ core
python tests/test_webots.py nao_flat_naoqi               :: the same through the real NAOqi + RLWalk (real time, about 1.5 min)
python tests/test_webots.py nao_flat --drive 1 2 3       :: random driving with stops and restarts, one 90 s run per seed
python tests/test_webots.py nao_ramp15 --compare build/a/core.dll build/b/core.dll
```

Results go to `build/webots/tests`.
