# Third-party components

This repository contains only original code, the generated MuJoCo model and the trained policy. The following are needed for some
uses, are **not included**, and are subject to their own licenses.

| Component | Used for | Where to get it |
|---|---|---|
| NAOqi C++ SDK 2.1.4.13, Linux 64 (`naoqi-sdk-2.1.4.13-linux64.tar.gz`) | headers for building the robot module | Aldebaran / SoftBank Robotics (NAO owners' downloads, community archives) |
| NAOqi simulator SDK 2.1.4.13, win32 VS2010 | NAOqi inside Webots, PC remote client | Aldebaran / SoftBank Robotics |
| Your robot's NAOqi, boost and system libraries | linking the robot module | copied from your own robot (see [robot.md](robot.md#building-the-module)) |
| Debian 6 "squeeze" i386 packages: gcc-4.4, libstdc++6-4.4-dev, libc6-dev, linux-libc-dev | headers and start files of the cross sysroot | downloaded automatically from archive.debian.org (GPL/LGPL, see the packages) |
| NAO V5 URDF ([ros-naoqi/nao_robot](https://github.com/ros-naoqi/nao_robot)) | source of `nao/nao_v5.xml` (BSD license, see that repository) | GitHub |
| NAO V50 meshes from Choregraphe 2.1 | optional visual meshes in MuJoCo (`python -m nao.meshes`) | your Choregraphe installation; do not redistribute |
| Webots NAO protos (Cyberbotics, "licensed for use only with Webots") | the robot in the Webots worlds | downloaded automatically by `webots/make.py` from the Webots repository |
| MuJoCo, mujoco-warp, NVIDIA Warp, PyTorch, NumPy, SciPy, pandas, matplotlib, cma, ziglang, pyelftools, pyserial | Python dependencies | PyPI (see `requirements.txt`) |

`prebuilt/librlwalk.so` is built from this repository's code and dynamically links against the NAOqi and system
libraries that are already present on the robot. None of them are included in the file.

NAO, NAOqi and Choregraphe are trademarks of Aldebaran / SoftBank Robotics. This project is not affiliated with or endorsed
by them.
