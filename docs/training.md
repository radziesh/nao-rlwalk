# Training

The policy is trained with PPO in **mujoco-warp** (MuJoCo on the GPU), with 4096 robots in parallel on one NVIDIA GPU.

```bat
:: fine-tune the published policy (recommended starting point)
python -m nao.ppo --run mine --iters 1000 --resume models/rlwalk.pt --push_min 1.2 --calm 5 --smooth 1.5

:: export and test it
python -m nao.export runs/mine/model.pt mine            :: -> build/mine/policy.dll + policy_weights.h
python tests/test_c.py runs/mine/model.pt               :: C code == training environment?
python tests/test_wsadqe.py build/mine/policy.dll       :: the main pre-robot test
```

On an RTX 5070, 1000 iterations take about 30 minutes. Each run folder `runs/<name>/` contains `model.pt` (the latest), periodic
snapshots, `log.jsonl` (one line per 10 iterations: rewards by term, mean time to fall, push scale, terrain level) and
`stdout.txt`. To keep a record, copy the files you changed (for example `nao/env.py`) into the run folder.

## Arguments of `nao.ppo`

| Argument | Default | Meaning |
|---|---|---|
| `--run` | trial | output folder `runs/<run>` |
| `--iters` | 300 | number of PPO iterations (24 policy steps × 4096 robots each) |
| `--minutes` | ∞ | stop after this time |
| `--envs` | 4096 | parallel robots |
| `--resume` | – | continue from a checkpoint (network, push scale, terrain levels, iteration counter) |
| `--push0` | 0.15 | initial push scale for a fresh run |
| `--push_min` | 0 | minimum push scale when resuming (the published policy used 1.2; the curriculum cap is 1.4) |
| `--lr` | 1e-3 | initial learning rate (adapted from the KL divergence) |
| `--smooth` | 1.0 | weight of the action-smoothness penalties (the published policy: 1.5) |
| `--calm` | 30 | weight of the calm-standing penalty when the command is zero (the published policy: 5) |
| `--sym` | off | also evaluate the network on the mirrored observation |
| `--seed` | 0 | random seed |

## History of the published policy

`models/rlwalk.pt` was not trained in one run. A first run of 3000 iterations learned to walk. It was followed by about 35 000
iterations of fine-tuning runs. Each one resumed from the previous policy with changes to the environment, the rewards or the
motor model, driven by logs from a real robot. If you train from scratch with the final environment, expect a few thousand
iterations before it walks well, and the result will not be identical. **Fine-tuning from `models/rlwalk.pt` is the reliable path.**

## The environment (`nao/env.py`)

### Model

- `nao/nao_v5.xml` (from the official NAO V5 URDF) is converted by `nao/train_model.py` into a lighter training model.
  The meshes are removed, the head and elbow yaw are welded, and each foot becomes 6 contact spheres on planes tangent to the terrain,
  plus a capsule used only for leg-to-leg collisions.
- Physics at 5 ms, policy at 20 ms. Between policy steps, the targets are interpolated the way the NAO DCM interpolates them.
- **Motor model**: a P(I)D-like position servo with gearbox friction (static and viscous), saturation, back-EMF, a command
  lag of 0–85 ms, a first-order torque filter, armature, and compliant hips and soles. Its parameters come from
  `nao/drive*.json`, which were identified from measurements of a real robot (see [identification.md](identification.md)).

### Domain randomisation (every episode)

- **Motor model**: every robot is a random blend of three identified parameter sets. `drive.json` is the measured robot. `drive_resonance.json`
  reproduces its heel-toe rocking. `drive_shaky.json` reproduces the torso shaking of a worn robot while walking. 65 % of the robots lean towards
  "shaky", up to 30 % beyond it. On top of that, per-joint gains, damping, friction and saturation are jittered.
- **Delays**: command lag 0–85 ms, sensor age 0–20 ms, IMU 0–50 ms later than the encoders.
- **Masses**: every body ±8 %, the torso −0.15 to +0.35 kg, the centre of mass shifted up to 2 cm forward/back, 1.5 cm sideways
  and 1.2 cm up/down.
- **Sensors**: joint offsets up to ±1.1° (hip and ankle roll ±2°), gyro and accelerometer bias, board-angle bias and
  its acceleration error, motor current gain/offset (no currents at all in 30 % of the episodes), FSR gain 0.55–1.05,
  bumpers occasionally dead.
- **Floor**: friction 0.4–1.1 (carpet 0.6–1.3) and contact softness up to a thick carpet.
- **Terrain curriculum**: 8 levels × 10 types: flat, waves, blocks, steps down/up, ramps down/up and rough ramps. A robot
  that walks far moves up a level, one that falls on the terrain moves down.

### Commands

Velocity commands imitate the way people steer:

- **Keyboard-like**: W/S/A/D/Q/E, W+Q/E and A/D+Q/E combinations, each axis at its own level of 20–100 %, held for 0.5–4 s, plus about 23 % standing.
- **Maze driver** (35 % of the robots): mostly forward, curves, turns in place and side steps held for 1.5–4 s, short
  stops, then forward again.
- **Smooth random** commands.

### Pushes

Pushes act on the torso for 60–240 ms, or slowly for 0.3–1 s, from all directions, with more of them from the front and from behind. 20 % of the robots are never pushed.
The strength grows with a curriculum. Standing robots get the strongest pushes, up to about 11 Ns at the final push scale of 1.4. While walking
the impulse is capped at 6 Ns.

### Rewards (main terms)

| Group | Terms |
|---|---|
| Tracking | linear and angular velocity tracking, no drift sideways/forward when the command is zero on that axis, turning in place on the spot |
| Gait | alternating stance by the gait clock, foot clearance and swing height, landing softly, step length, the leg on the turn/side direction first |
| Posture | upright torso, knees not too bent, hips/ankles near the stance pose, arms near their pose, feet parallel, no toe-in, a minimum foot gap, soles flat on the ground |
| Push recovery | absorb small pushes without stepping; when the capture point leaves the support area, step; afterwards stand still without extra steps |
| Smoothness | action rate (first and second difference), joint acceleration, torque, power, joint limits, self-collisions, ground contact of anything but the feet |
| Side steps | little lean onto the leading leg, little yaw drift and little forward/backward drift during A/D |

The exact terms and weights are in `NaoEnv._reward` in `nao/env.py`. `log.jsonl` reports each term separately, which helps
to see what a change did.

## Exporting

```bat
python -m nao.export runs/x/model.pt name
```

This writes `build/name/policy_weights.h` (weights, normalisation, gait and logic constants from `nao/config.py`) and
`build/name/policy.dll` for the tests. Then:

- Webots: `python webots/deploy.py runs/x/model.pt [--module]`
- Robot: `python robot/build_robot.py runs/x/model.pt`

**Constants are exported together with the network.** `nao/config.py` (thresholds, the frozen pose, gait timing) goes into the
header. If you change them, the C logic and the training environment stay the same, and `tests/test_c.py` checks it.
