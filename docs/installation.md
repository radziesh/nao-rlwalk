# Installation

What you need depends on what you want to do. Everything was developed on **Windows 11** and is documented for it.
The training and MuJoCo parts are plain Python and should also work on Linux, but that is untested. The Webots/NAOqi
bridge, the PC remote and the robot build are Windows-only as written.

| Goal | Python env | NVIDIA GPU | Webots | NAOqi simulator SDK + VC++ 2010 | NAOqi Linux SDK + robot libs |
|---|:-:|:-:|:-:|:-:|:-:|
| Run the prebuilt module on a NAO | – | – | – | – | – |
| MuJoCo tests of the policy (CPU) | ✔ | – | – | – | – |
| Webots worlds without NAOqi | ✔ | – | ✔ | – | – |
| Webots worlds with real NAOqi, Choregraphe, PC remote | ✔ | – | ✔ | ✔ | – |
| Train / fine-tune | ✔ | ✔ | – | – | – |
| Build the robot module yourself | ✔ | – | – | – | ✔ |

## 1. Python environment

Install **Python 3.12** (64-bit) from python.org, then, in the repository folder:

```bat
py -3.12 -m venv .venv
.venv\Scripts\activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

`requirements.txt` pins the exact versions the project was tested with. PyTorch comes from the CUDA 12.8 index.
For CPU-only use (tests, Webots), you can install the CPU build of torch instead.

Check:

```bat
python -m nao.export models/rlwalk.pt rlwalk      :: writes build/rlwalk/policy_weights.h and policy.dll
python tests/test_c.py models/rlwalk.pt            :: needs the GPU (it runs the training environment)
```

`nao.export` compiles the C policy with clang from the `ziglang` package, so you need no Visual Studio for this.

### GPU (training only)

Any recent NVIDIA GPU with a driver that supports CUDA 12.8. The default of 4096 parallel robots was used on an RTX 5070
with 12 GB (30–40 PPO iterations per minute). If you run out of memory, use `--envs 2048`.

## 2. Webots (optional)

Install **Webots R2027a** from https://cyberbotics.com. The generator downloads the official NAO protos on first use
(internet needed once):

```bat
python webots/make.py                         :: robot protos + 16 worlds in webots/worlds
python webots/deploy.py models/rlwalk.pt      :: builds build/webots/core.dll (+ the NAOqi parts if the SDK is present)
```

`make.py` writes `webots/controllers/*/runtime.ini`, which points Webots to `.venv\Scripts\python.exe` in this repository. So
create the virtual environment first, and run `make.py` again if you move the folder.

## 3. NAOqi inside Webots (optional)

The `*_naoqi` worlds run the **real NAOqi 2.1.4** (the PC simulator build) with the real RLWalk module. You need:

1. **NAOqi simulator SDK 2.1.4.13 for Windows (win32, VS2010)**. Aldebaran/SoftBank Robotics no longer distributes it
   publicly. If you own a NAO, look in your old downloads or in the SoftBank community archives. Extract it so that
   `webots/naoqi/sdk/bin/naoqi-bin.exe`, `webots/naoqi/sdk/lib/alnaosim.lib` and
   `webots/naoqi/sdk/share/alrobotmodel/models/NAOH25V50.xml` exist. Its `toolchain.xml` reads `name="simulator-sdk"`.
2. **Microsoft Visual C++ 2010 Express** (or Visual Studio 2010). The SDK's C++ libraries only link with this compiler. The build
   scripts call `C:\Program Files (x86)\Microsoft Visual Studio 10.0\VC\bin\vcvars32.bat`.

Then:

```bat
python webots/deploy.py models/rlwalk.pt --module
```

This builds `webots/naoqi/out/bridge.exe` and `rlwalk.dll`, copies the module and the 32-bit policy into the SDK, and
installs a lighter `autoload.ini` that loads only the NAOqi modules RLWalk needs. The original is kept as
`autoload.ini.orig`.

## 4. PC remote control (optional)

`client/nao_remote.py` talks to NAOqi through a small helper, `client/bin/naoqi_link.exe`, built with the same SDK and compiler:

```bat
client\build_link.bat
```

The Pelco-D joystick needs `pyserial` (in requirements). The game pad uses XInput, which is built into Windows.

## 5. Building the robot module (optional)

Not needed if you use `prebuilt/librlwalk.so`. To build it yourself (for example after training a new policy):

1. The **NAOqi C++ SDK 2.1.4.13 for Linux 64** (`naoqi-sdk-2.1.4.13-linux64.tar.gz`). Only its headers are used, and they are the
   same for the 32-bit robot.
2. The robot's shared libraries, collected from your robot with one ssh command.
3. Debian 6 i386 headers and start files. `robot/make_toolchain.py` downloads them from archive.debian.org.

See [robot.md › Building the module](robot.md#building-the-module). The compiler is clang/lld from the `ziglang` pip
package, so no Linux machine or virtual machine is needed.

## 6. Visual meshes (optional, cosmetic)

The MuJoCo model works without meshes: they have no mass and no collisions, and are only drawn by the MuJoCo viewer. If you
have **Choregraphe 2.1** installed, you can convert its NAO V50 meshes locally:

```bat
python -m nao.meshes "C:\Program Files (x86)\Aldebaran Robotics\Choregraphe Suite 2.1\share\alrobotmodel\meshes\nao\V50"
```

The result goes to `assets/` (git-ignored). The meshes belong to Aldebaran/SoftBank Robotics, so do not redistribute them.

## 7. Rebuilding the MuJoCo model (optional)

`nao/nao_v5.xml` is included. It was generated from the NAO V5 URDF of
[ros-naoqi/nao_robot](https://github.com/ros-naoqi/nao_robot) by `python -m nao.build_model`, which expects that repository
in `nao_robot-master/` next to `nao/`, plus the meshes from step 6. You only need this if you change the model generator.
