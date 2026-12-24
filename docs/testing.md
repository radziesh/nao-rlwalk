# Testing

All the MuJoCo tests run **the exact C policy** (`build/<name>/policy.dll`, compiled from `robot/nao_policy.c`) on the
reference simulation of the robot (`nao/robot_sim.py`) with the identified motor models. They run on the CPU and in
parallel. First export the policy:

```bat
python -m nao.export models/rlwalk.pt rlwalk        :: -> build/rlwalk/policy.dll
```

| Command | What it checks | Good result (published policy) |
|---|---|---|
| `python tests/test_c.py models/rlwalk.pt` | the C code computes the same as the training environment (GPU) | max command difference < 1e-5 rad |
| `python tests/test_env.py` | the GPU environment agrees with the reference simulation, plus speed | – |
| `python tests/test_wsadqe.py build/rlwalk/policy.dll` | **the main pre-robot test**: WSADQE scenario + light pushes on the motor variants | no falls |
| `python tests/test_push.py build/rlwalk/policy.dll` | pushes while standing (8 directions × 3 seeds, 1–4 Ns) and while walking (1–3 Ns), steady-walking speed and rocking | standing: 2 Ns ≤ 1/24 falls, 3 Ns ≈ 4/24; walking 2 Ns ≈ 15/80 |
| `python tests/test_drive.py build/rlwalk/policy.dll` | 90 s of random driving with stops and restarts, like a person at the keyboard | 0 falls after stops |
| `python tests/test_fall.py` | after a detected fall: all motors limp in the same DCM cycle, policy stopped, in every phase (needs `build/webots/core.dll` from `webots/deploy.py`) | all phases "limp" |
| `python tests/test_fall_margin.py build/a` | is the fall detection too sensitive? (pushes with the detection off) | survivors tilt < 25° |
| `python tests/shake.py build/rlwalk/policy.dll` | ankle shaking by frequency band while walking, turning and standing | – (compare policies) |
| `python tests/gait.py build/rlwalk/policy.dll --key W` | gait naturalness: wobble by frequency, step size, foot height, landing speed; `--film DIR` saves pictures | – |
| `python tests/test_measure_sim.py` | the measurement trajectories of `robot/measure.py` are safe in simulation | no falls |
| `python tests/test_webots.py ...` | headless Webots, see [webots.md](webots.md#headless-tests) | ok |

Most tests accept several DLLs to compare policies side by side, for example
`python tests/test_push.py build/a/policy.dll build/b/policy.dll`.

## Motor model variants used in the tests

- `full`: the measured drive (`nao/drive.json`).
- `resonance`: the variant that reproduces the robot's heel-toe rocking (`nao/drive_resonance.json`).
- `shaky`: the variant fitted to the torso shaking of a worn robot while walking (`nao/drive_shaky.json`).
- Suffixes for robustness checks, for example `full-i` (no motor currents) and `full-z` (no yaw gyro).

## Before running on the robot

1. `tests/test_c.py` passes (the robot runs exactly what was trained).
2. `tests/test_wsadqe.py` shows no falls.
3. `tests/test_drive.py` shows no falls after stops.
4. `tests/test_fall.py` passes with the module core you are going to build.
5. Webots: `nao_flat` and `nao_flat_naoqi` walk with WSADQE and survive light pushes.
6. `robot/build_robot.py` reports `missing in the robot libraries: 0` and `missing []` for the symbol versions.
