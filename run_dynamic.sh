#!/usr/bin/env bash
# Build the ROS 1 simulation in a workspace local to this checkout.
set -e
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ws="$root/.catkin_ws"
source /opt/ros/noetic/setup.bash

mkdir -p "$ws"
build="$ws/build"
# Keep a previous symlink-based workspace intact when upgrading a checkout.
if [[ -f "$build/CMakeCache.txt" ]] && ! grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$root/src" "$build/CMakeCache.txt"; then
    build="$ws/build-src"
fi

# Use a consistent set of distro headers when /usr/local also contains PCL.
libdir="/usr/lib/$(gcc -print-multiarch)/cmake"
echo "正在检查并构建 TGH 仿真，日志见 $ws/build.log"
if ! catkin_make -C "$ws" --source "$root/src" --build "$build" -j"${TGH_BUILD_JOBS:-4}" \
    -DPYTHON_EXECUTABLE=/usr/bin/python3 -DEigen3_DIR=/usr/lib/cmake/eigen3 \
    -DPCL_DIR="$libdir/pcl" -DOpenCV_DIR="$libdir/opencv4" \
    > "$ws/build.log" 2>&1
then
    grep -m 5 -E 'CMake Error|error:|undefined reference' "$ws/build.log" >&2 || true
    tail -n 20 "$ws/build.log" >&2
    exit 1
fi

source "$ws/devel/setup.bash"
if [[ "${1:-}" == --build-only ]]; then
    exit 0
fi
if [[ " $* " != *" headless:="* ]]; then
    set -- headless:=false "$@"
fi
exec roslaunch plan_manage dynamic_research.launch "$@"
