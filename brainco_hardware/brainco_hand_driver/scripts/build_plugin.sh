#!/usr/bin/env bash
# Build the hardware plugin, libbrainco_hand_driver.so, with g++ alone: for a hand board, which has no colcon.
# It must be built on the machine that runs it, against that machine's ROS packages.
#
# Usage: build_plugin.sh <folder with libbc_stark_sdk.so v2.0.2> <output file>
set -euo pipefail

sdk_dir="$1"
output="$2"
package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ros="/opt/ros/${ROS_DISTRO:-humble}"

includes=(-I"$package_dir/include" -I"$package_dir/vendor/dist/include")
for dir in "$ros"/include/*/; do
  includes+=(-isystem "$dir")
done

g++ -std=c++17 -O2 -fPIC -shared -Wall -Wextra -DENABLE_CANFD=1 "${includes[@]}" \
  "$package_dir"/src/{brainco_hand_api,brainco_hand_hardware,transport_session_base,modbus_session,sdk_helpers,canfd_session}.cpp \
  -L"$sdk_dir" -lbc_stark_sdk -L"$ros/lib" -lclass_loader -lrclcpp_lifecycle -lrclcpp -lrcutils \
  -lrealtime_tools -lcontrol_msgs__rosidl_typesupport_cpp \
  -Wl,--allow-shlib-undefined -Wl,-rpath,'$ORIGIN' -o "$output"
