# Measuring your robot and fitting the motor model

The published policy was trained on a motor model identified from one NAO V5. Training randomises the model widely around those values, so it
should work on other V5 robots. If your robot behaves very differently (shakes a lot, drifts, falls easily), you can
measure it and fine-tune a policy for it.

## 1. Measurements on the robot (`robot/measure.py`, Python 2.7 on the robot)

```bash
scp robot/measure.py robot/fall_manager.py nao@<robot>:/home/nao/
ssh nao@<robot>
python measure.py              # lists the modes
python measure.py steps        # for example
```

| Mode | Time | Robot | What it does |
|---|---|---|---|
| `steps` | ~75 s | standing | ankle steps of 1° and 2°, then silence: free rocking, stiffness, damping |
| `upright` | ~75 s | standing | the same with the knees at about 17° |
| `ankles` | ~85 s | standing | AnklePitch chirp 0.5–5 Hz, amplitudes 0.25 / 0.5 / 1° |
| `sides` | ~85 s | standing | AnkleRoll + HipRoll chirp (shifting the weight sideways) |
| `knees` | ~85 s | standing | knee chirp, with hip and ankle compensating |
| `air` | ~4 min | suspended | steps and chirps of every leg joint |
| `imu` | ~40 s | in hands, stiff | rock the torso front-back, then sideways, 1–3 Hz, about ±10° |
| `fsr` | manual | – | known weights on the feet, 5 s each |
| `slack` | manual | lying / in hands | move every joint back and forth (gear backlash) |

Safety in all modes:

- Touching the head makes all motors limp.
- A tilt above 17° in the standing modes makes all motors limp.
- Ctrl+C returns the robot to the start pose and sits it down.
- The Fall Manager is disabled only with `--no-fall-manager`, which needs the consent from `fall_manager.py allow`, and it is always enabled again afterwards.

The trajectories are sent to the DCM 0.4 s ahead with timestamps. The commanded value and the encoder come from the same snapshot,
so the measured delays do not depend on Python's timing. Each run writes `meas_<mode>_<date>.csv`. Copy these files to
`robot_data/` in the repository (git-ignored). `python tests/test_measure_sim.py` checks in simulation that the trajectories are safe.

## 2. Fitting

```bat
python -m nao.ident_air                     :: delays and gains in the air        -> robot_data/ident_air.json
python -m nao.ident_stand [seconds] [seed]  :: standing measurements, CMA-ES       -> nao/drive.json (seed 1: overwrites it, keep a copy) or robot_data/drive_<seed>.json
python -m nao.ident_stand resonance         :: windows that emphasise the rocking  -> a resonance variant
python -m nao.ident_plot file.png           :: measured vs simulated traces
```

`nao/robot_sim.py` is the reference simulation: a DC motor with back-EMF, a P/I/D servo, gearbox friction (static,
Coulomb and viscous), a command lag, a torque filter, saturation, and compliant hips and soles. `ident_stand` fits its parameters
to the measured windows (gyro and encoders).

## 3. Using the new model

The environment mixes `nao/drive.json`, `nao/drive_resonance.json` and `nao/drive_shaky.json` (see
[training.md](training.md#domain-randomisation-every-episode)). Replace or add your fitted sets, check that `tests/test_env.py`
still agrees, then fine-tune:

```bat
python -m nao.ppo --run myrobot --iters 1000 --resume models/rlwalk.pt --push_min 1.2 --calm 5 --smooth 1.5
```

## 4. Reading the walking log

The module log (`/home/nao/rlwalk_log.csv`, see [architecture.md](architecture.md#log)) is the best source for what goes
wrong on the real robot. Look at:

- **Load per foot**: the sum of the four `fsr_L*` columns against the four `fsr_R*` columns. A robot that leans on one leg all the time has a joint offset
  (the automatic roll trim handles up to ±2.5°).
- **Turning**: the gyro `gz` while walking with W. A constant turn shows asymmetry, and the heading hold is then working hard (look at `wz`).
- **Shaking**: band power of `gx`, `gy` at 3–12 Hz while walking.
- **Commanded vs measured joints**: `cmd_*` against `q_*`. A large lag or overshoot means the motor model differs from your robot.
