#!/usr/bin/env bash
# Convenience runner script for WSL Ubuntu terminal
set -e

# Change to script directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Source ROS 2 and workspace
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

if [ -f "install/setup.bash" ]; then
    source install/setup.bash
fi

# Execute Python runner with all passed arguments
python3 run_experiments.py "$@"
