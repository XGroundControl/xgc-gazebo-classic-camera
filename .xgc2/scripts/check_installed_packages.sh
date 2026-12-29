#!/usr/bin/env bash
set -euo pipefail

reject_match() {
  if grep "$@"; then
    echo "Unexpected content matched a package exclusion check" >&2
    return 1
  else
    test "$?" -eq 1
  fi
}

test -f /usr/share/xgc2/process-definitions/gazebo-static-camera.json
test -x /opt/ros/noetic/lib/gazebo_sim_camera/gazebo_camera_from_extrinsic.py
bash "$(dirname "$0")/check_camera_contract.sh"

ROS_DISTRO="${ROS_DISTRO:-noetic}"
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
: "${SELECTED_PYTHON:?explicit managed Python interpreter required}"
[[ "${SELECTED_PYTHON}" == /* && -x "${SELECTED_PYTHON}" ]]
"${SELECTED_PYTHON}" -c 'import sys; assert sys.version_info >= (3, 8); import xgc_xrpc, rospy, tf, xgc_camera_contract.document, xgc_camera_ros1.record_facts'
/opt/ros/noetic/lib/gazebo_sim_camera/gazebo_camera_from_extrinsic.py --help >/dev/null
SHARE="/opt/ros/${ROS_DISTRO}/share/gazebo_sim_camera"
tests="$(cd "$(dirname "$0")/../../test" && pwd)"
test ! -e "$SHARE/src" && test ! -e "$SHARE/test"
XGC_TEST_INSTALLED_CAMERA=1 "$SELECTED_PYTHON" -B "$tests/test_camera_launch_pose.py"
XGC_TEST_INSTALLED_CAMERA=1 "$SELECTED_PYTHON" -B "$tests/test_camera_initial_pose.py"
PLUGIN="/opt/ros/${ROS_DISTRO}/lib/libxgc_gazebo_media_camera.so"

dpkg -s ros-noetic-xgc-gazebo-sim-camera >/dev/null
if dpkg-query -W -f='${Depends}' ros-noetic-xgc-gazebo-sim-camera | grep -E 'ros-noetic-xgc-gazebo-sim-worlds|ros-noetic-xgc-vrpn-bridge|ros-noetic-rviz|python3-opencv|ros-noetic-gazebo-(ros|plugins)'; then
  echo "Unexpected host, visualization or world dependency." >&2
  exit 1
fi
needed="$(readelf -d "$PLUGIN" | grep '(NEEDED)')"
grep -Fq 'libxgc2_simulation_ros_master.so' <<<"$needed"
grep -Fq 'libxgc_xrpc_http.so' <<<"$needed"
if grep -E 'libxgc2_(gazebo_scene_(contact|geometry|motion|system)|scene_model|simulation_(world|entity_ack|sensor_ack|ros_data))\.so' <<<"$needed"; then
  echo "The camera must only link the scene APIs it consumes." >&2
  exit 1
fi
COPYRIGHT="/usr/share/doc/ros-noetic-xgc-gazebo-sim-camera/copyright"
test -s "${COPYRIGHT}"
grep -Fq 'Copyright (c) 2010-2024 NVIDIA Corporation' \
  "$COPYRIGHT"
grep -Fq 'MIT License' "${COPYRIGHT}"
grep -Fq 'Copyright (c) 2026 XGC2' "${COPYRIGHT}"
grep -Fq 'BSD 3-Clause License' "${COPYRIGHT}"
grep -Fq 'Copyright (c) 2026, XGC2 contributors' "${COPYRIGHT}"
grep -Fq 'libnvidia-encode.so.1' "${COPYRIGHT}"
grep -Fq 'FFmpeg/nv-codec-headers' "${COPYRIGHT}"
if grep -Eq 'PENDING|(^|[^[:alnum:]_])TODO([^[:alnum:]_]|$)|LicenseRef-XGC-NonCommercial-1\.0|VERIFY BEFORE|NOT FOUND' "${COPYRIGHT}"; then
  echo "Unexpected placeholder or forbidden license token in ${COPYRIGHT}" >&2
  exit 1
fi
if dpkg -L ros-noetic-xgc-gazebo-sim-camera | grep -Eq 'lib(nvjpeg|cudart|nvidia-encode|xgc_gazebo_snapshot_jpeg_hardware)\.so'; then
  echo "The camera package must not redistribute NVIDIA/CUDA/nvJPEG runtime libraries." >&2
  exit 1
fi
dpkg -s ros-noetic-foxglove-msgs ros-noetic-xgc-camera-msgs >/dev/null
dpkg -s libgl1 libglew2.1 libjpeg8 >/dev/null
test "$(rospack find gazebo_sim_camera)" = "${SHARE}"
test -x "/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_camera/camera_contract_test.py"
test -x "/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_camera/place_world_camera"
test -f "${SHARE}/urdf/fixed_rgb_camera.urdf.xacro"
test -f "${SHARE}/config/world_camera_profiles.yaml"
test -f "${PLUGIN}"
PLUGIN_DEPENDENCIES="$(ldd "${PLUGIN}")"
reject_match -q 'not found' <<<"${PLUGIN_DEPENDENCIES}"
grep -q 'libgazebo_sensors.so' <<<"${PLUGIN_DEPENDENCIES}"
grep -q 'libGLEW.so.2.1' <<<"${PLUGIN_DEPENDENCIES}"
grep -q 'libjpeg.so.8' <<<"${PLUGIN_DEPENDENCIES}"
grep -q 'libGL.so.1' <<<"${PLUGIN_DEPENDENCIES}"
grep -q 'libroscpp.so' <<<"${PLUGIN_DEPENDENCIES}"
grep -a -q 'libnvidia-encode.so.1' "${PLUGIN}"
grep -q 'xacro.load_yaml' "${SHARE}/urdf/fixed_rgb_camera.urdf.xacro"
grep -q 'libxgc_gazebo_media_camera.so' "${SHARE}/urdf/fixed_rgb_camera.urdf.xacro"
grep -q 'type="camera_contract_publisher.py"' "${SHARE}/launch/static_camera.launch"
reject_match -q 'command="xacro\|native_entity' "${SHARE}/launch/static_camera.launch"
env -i "/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_camera/place_world_camera" --help >/dev/null

EXPANDED_PROFILE="$(mktemp)"
trap 'rm -f "${EXPANDED_PROFILE}"' EXIT
/opt/ros/noetic/bin/xacro "${SHARE}/urdf/fixed_rgb_camera.urdf.xacro" \
  camera_profile:=world_wide_4k30_110 media_control_endpoint:=/granted/media.sock \
  media_control_target_id:=package-contract media_rtp_port:=26417 >"${EXPANDED_PROFILE}"
grep -q '<width>3840</width>' "${EXPANDED_PROFILE}"
grep -q '<height>2160</height>' "${EXPANDED_PROFILE}"
grep -q '<update_rate>30.0</update_rate>' "${EXPANDED_PROFILE}"

# --files only validates installed launch composition; it starts no process and
# therefore uses allocated endpoint strings, never a readiness probe.
CONTRACT_ARGS=(media_control_endpoint:=/granted/media.sock
  media_control_target_id:=package-contract python_executable:="${SELECTED_PYTHON}")
roslaunch --files gazebo_sim_camera static_camera.launch "${CONTRACT_ARGS[@]}" >/dev/null
roslaunch --files gazebo_sim_camera camera_ar_rviz.launch >/dev/null
echo "Installed package check passed"
