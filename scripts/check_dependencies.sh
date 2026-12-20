#!/usr/bin/env bash
# Report the dependencies of the currently sourced ROS development environment.

package_version_ok() {
  [[ $1 != ros-*-gtsam ]] || dpkg --compare-versions "$2" ge 4.2
}

check_package() {
  local package=$1 info
  info=$(dpkg-query -W -f='${db:Status-Status} ${Version}' "$package" 2>/dev/null)
  if [[ $info == installed\ * ]]; then
    local version=${info#installed }
    if package_version_ok "$package" "$version"; then
      printf '[OK] %s %s\n' "$package" "$version"
    else
      echo "[INCOMPATIBLE] $package $version. Set GTSAM_DIR to GTSAM 4.2 or later."
      manual_setup=1
    fi
  else
    printf '[MISSING] %s\n' "$package"
    missing_packages+=("$package")
  fi
}

# Read paths from the pinned Sophus build tree without running its CMake code.
check_sophus() {
  local config="${Sophus_DIR:-}/SophusConfig.cmake" includes library
  if [[ -f $config ]]; then
    includes=$(awk -F'"' '/Sophus_INCLUDE_DIRS/ {print $2}' "$config")
    library=$(awk -F'"' '/Sophus_LIBRARIES/ {print $2}' "$config")
    if [[ -f ${includes%%;*}/sophus/se3.h && -f $library ]]; then
      echo "[OK] Sophus $config"
      return
    fi
  fi
  echo '[MISSING] Export Sophus_DIR pointing to the non-template Sophus build.'
  manual_setup=1
}

check_livox() {
  local prefix driver
  local -a prefixes
  IFS=: read -ra prefixes <<< "${AMENT_PREFIX_PATH:-}"
  for prefix in "${prefixes[@]}"; do
    driver="$prefix/share/livox_ros_driver2"
    if [[ -f $driver/cmake/livox_ros_driver2Config.cmake &&
          -f $driver/msg/CustomMsg.msg && -f $driver/msg/CustomPoint.msg ]]; then
      echo "[OK] livox_ros_driver2 $prefix"
      return
    fi
  done
  echo '[MISSING] Source the Jazzy livox_ros_driver2 workspace.'
  manual_setup=1
}

check_gtsam() {
  local dir=${GTSAM_DIR:-} version prefix
  local -a prefixes
  if [[ -z $dir ]]; then
    IFS=: read -ra prefixes <<< "${CMAKE_PREFIX_PATH:-}"
    for prefix in "${prefixes[@]}"; do
      if [[ -f $prefix/lib/cmake/GTSAM/GTSAMConfig.cmake ]]; then
        dir="$prefix/lib/cmake/GTSAM"
        break
      fi
    done
  fi
  if [[ -n $dir ]]; then
    version=$(awk -F'"' '/set\(PACKAGE_VERSION "/ {print $2; exit}' \
      "$dir/GTSAMConfigVersion.cmake" 2>/dev/null)
    if [[ -f $dir/GTSAMConfig.cmake ]] && dpkg --compare-versions "${version:-0}" ge 4.2; then
      echo "[OK] GTSAM $version $dir"
    else
      echo "[INCOMPATIBLE] Check GTSAM_DIR=$dir (requires GTSAM 4.2 or later)."
      manual_setup=1
    fi
  else
    check_package "ros-$ROS_DISTRO-gtsam"
  fi
}

check_dependencies() {
  local release package glog_version
  local -a ros_packages=(geometry-msgs diagnostic-msgs nav-msgs std-msgs sensor-msgs
    visualization-msgs cv-bridge tf2-msgs)
  missing_packages=()
  manual_setup=0
  release=$(lsb_release -rs)
  case "$(lsb_release -is)/$release/${ROS_VERSION:-}/${ROS_DISTRO:-}" in
    Ubuntu/20.04/1/noetic)
      ros_packages+=(catkin roscpp rospy tf pcl-ros eigen-conversions image-transport
        message-generation message-runtime rostest rosbag)
      ;;
    Ubuntu/24.04/2/jazzy)
      ros_packages+=(ament-cmake rclcpp rcl-interfaces builtin-interfaces rclpy
        tf2 tf2-ros pcl-conversions launch-ros ament-index-python rosgraph-msgs
        rmw-cyclonedds-cpp
        rosidl-default-generators rosidl-default-runtime rosidl-runtime-py
        rosbag2-py rosbag2-storage-mcap rosbag2-storage-sqlite3)
      ;;
    *)
      echo 'Source Noetic on Ubuntu 20.04 or Jazzy on Ubuntu 24.04.' >&2
      return 2
      ;;
  esac
  printf 'Ubuntu %s (%s), ROS %s %s\n' "$release" "$(uname -m)" "$ROS_VERSION" "$ROS_DISTRO"
  if command -v c++ >/dev/null; then
    c++ --version | head -n 1
  fi
  for package in build-essential cmake pkg-config libeigen3-dev libpcl-dev libopencv-dev \
      libgtest-dev python3-numpy python3-psutil python3-yaml; do
    check_package "$package"
  done
  for package in "${ros_packages[@]}"; do
    check_package "ros-$ROS_DISTRO-$package"
  done
  if [[ -n ${glog_DIR:-} && -f $glog_DIR/glog-config.cmake ]]; then
    echo "[OK] glog $glog_DIR"
  elif glog_version=$(pkg-config --modversion libglog 2>/dev/null); then
    echo "[OK] libglog $glog_version (pkg-config)"
  else
    check_package libgoogle-glog-dev
  fi
  check_gtsam
  check_sophus
  if [[ $ROS_VERSION == 2 ]]; then
    check_package python3-colcon-common-extensions
    check_livox
  fi
  (( ${#missing_packages[@]} == 0 && manual_setup == 0 ))
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
  if (( $# )); then
    echo "Usage: $0" >&2
    exit 2
  fi
  check_dependencies
fi
