#!/usr/bin/env bash
# Build only the RTAB-Map ROS SLAM wrapper in a separate, user-owned overlay.
set -eo pipefail

tool_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
overlay_dir="${1:-${XDG_DATA_HOME:-$HOME/.local/share}/slam-rtabmap-wallrate}"
revision=cb2117f1ed6674cf7cfc644d7bb4ffc0b567b364  # RTAB-Map ROS 0.23.13

source /opt/ros/jazzy/setup.bash
mkdir -p -- "$overlay_dir"
cd -- "$overlay_dir"
if [[ ! -d rtabmap_ros ]]; then
  git clone --depth 1 --branch 0.23.13 \
    https://github.com/introlab/rtabmap_ros.git rtabmap_ros
fi
if [[ "$(git -C rtabmap_ros rev-parse HEAD)" != "$revision" ]]; then
  printf 'Expected RTAB-Map ROS revision %s in %s/rtabmap_ros\n' "$revision" "$PWD" >&2
  exit 1
fi
patch="$tool_dir/rtabmap-wallrate.patch"
if ! git -C rtabmap_ros apply --reverse --check "$patch" 2>/dev/null; then
  git -C rtabmap_ros apply "$patch"
fi
# Disallow unrelated changes in the wrapper this overlay will install.
if ! diff -u "$patch" <(
  git -C rtabmap_ros diff -U3 --no-ext-diff --no-color --no-textconv HEAD -- rtabmap_slam |
    sed '/^index /d'
); then
  printf 'Unexpected RTAB-Map SLAM changes. Use a fresh overlay directory.\n' >&2
  exit 1
fi
colcon build --base-paths rtabmap_ros/rtabmap_slam \
  --allow-overriding rtabmap_slam \
  --event-handlers console_cohesion- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
printf 'Load this after the SLAM workspace: source %q\n' "$PWD/install/local_setup.bash"
