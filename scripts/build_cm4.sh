#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
BUILD_TYPE="${BUILD_TYPE:-Release}"

if [[ "$(uname -m)" != "aarch64" ]]; then
  echo "Warning: current architecture is $(uname -m), not aarch64." >&2
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble setup file was not found: /opt/ros/humble/setup.bash" >&2
  exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
  echo "colcon is not installed or not in PATH." >&2
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "${WORKSPACE_ROOT}"

# x86/LattePanda에서 만들어진 산출물을 CM4에서 재사용하지 않는다.
rm -rf build install log

# 기존 저장소의 예제 패키지 전체가 아니라 실제 Palletrone 실행에 필요한
# 패키지와 의존 패키지만 빌드한다.
colcon build \
  --symlink-install \
  --packages-up-to px4_ros_com quadrotor_controller keyboard_teleop_v3 \
  --cmake-args "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}" \
  --event-handlers console_cohesion+

echo
echo "Build complete. Run: source ${WORKSPACE_ROOT}/install/setup.bash"
