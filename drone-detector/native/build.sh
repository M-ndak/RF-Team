#!/bin/sh
# Builds the core for this computer (Linux or Raspberry Pi):  sh native/build.sh
# With "windows" it cross-compiles the Windows DLL (needs mingw-w64).
cd "$(dirname "$0")" || exit 1
F="-O3 -std=c++17 -ffast-math -fno-finite-math-only -shared"
if [ "$1" = windows ]; then
  x86_64-w64-mingw32-g++-posix $F -march=x86-64-v2 -static -s -o ../dronedet/dronecore-x64.dll dronecore.cpp
elif [ "$(uname -m)" = aarch64 ]; then
  g++ $F -mcpu=native -fPIC -o ../dronedet/dronecore-arm64.so dronecore.cpp -pthread
else
  g++ $F -march=x86-64-v2 -fPIC -o ../dronedet/dronecore-x64.so dronecore.cpp -pthread
fi && echo Built
