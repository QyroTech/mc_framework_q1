#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Source ROS2 environment
if [ -z "$AMENT_PREFIX_PATH" ]; then
    if [ -f /opt/ros/humble/setup.bash ]; then
        source /opt/ros/humble/setup.bash
        echo "Sourced /opt/ros/humble/setup.bash"
    fi
fi

echo "=========================================="
echo "Building aimdk_msgs package"
echo "=========================================="

# Cleanup function to restore setup.py
cleanup() {
    if [ -f setup.py.bak ]; then
        mv setup.py.bak setup.py
        echo "Restored setup.py.bak -> setup.py"
    fi
}
trap cleanup EXIT

# Temporarily rename setup.py to avoid colcon treating root as ament_python package
if [ -f setup.py ]; then
    mv setup.py setup.py.bak
    echo "Temporarily moved setup.py -> setup.py.bak"
fi


# Clean old build artifacts
echo "Cleaning old build artifacts..."
rm -rf build/aimdk_msgs install/aimdk_msgs log/aimdk_msgs

# Build only aimdk_msgs package
echo "Running colcon build --packages-select aimdk_msgs..."
colcon build --packages-select aimdk_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "=========================================="
echo "Build complete!"
echo "=========================================="
echo ""
echo "To use the messages, source the workspace:"
echo "  source install/setup.bash"
echo "  pip install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple"
echo ""
echo "Then run your application:"
echo "  python3 examples/run_q1.py"
