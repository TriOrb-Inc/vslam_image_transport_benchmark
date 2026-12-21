#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/benchmark_ws/install/setup.bash
exec "$@"
