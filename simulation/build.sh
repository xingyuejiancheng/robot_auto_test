#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
g++ -O2 -std=c++17 simulation/controller/test.cpp -o /tmp/test_mppi
/tmp/test_mppi
cmake -S simulation/controller -B /tmp/mppi_build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/regression
cmake --build /tmp/mppi_build -j1
cmake --install /tmp/mppi_build
sha256sum simulation/controller/{CMakeLists.txt,plugin.xml,plugin.cpp,mppi.hpp} \
  simulation/airport/{algorithms/towing.hpp,adapters/controller.cpp,adapters/planner.cpp} >/opt/regression/towing.sha256
