cmake_minimum_required(VERSION 2.8.12...3.10)
project(rlwalk)
find_package(qibuild)

# Network and observations: the same files as used by the MuJoCo test (weights are written by nao/export.py)
set(_policy ${CMAKE_CURRENT_SOURCE_DIR}/../robot/nao_policy.c)
set_source_files_properties(${_policy} PROPERTIES COMPILE_FLAGS "-std=gnu99 -O3 -ffast-math -fno-finite-math-only")

qi_create_lib(rlwalk SHARED main.cpp rlwalk.h rlwalk.cpp core.h core.cpp remote.h remote.cpp ${_policy} SUBFOLDER naoqi)
qi_use_lib(rlwalk ALCOMMON ALPROXIES ALMEMORYFASTACCESS)
