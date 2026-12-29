#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${REPO_ROOT}"
# The world owner selects the optional tracking plugin for the whole simulation.
if grep -Eq 'gazebo[-_](sim|classic)[-_]vrpn[-_]bridge|libgazebo_sim_vrpn_system_plugin\.so' \
    .xgc2/product.yml .xgc2/scripts/package_debs.sh package.xml launch/*.launch; then
  echo 'VRPN must be selected by the world profile, not by an individual model' >&2
  exit 1
fi

export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-/tmp/xgc2-gazebo-sim-camera-pycache}"
for script in .xgc2/scripts/*.sh; do bash -n "$script"; done
bash .xgc2/scripts/check_camera_contract.sh
python3 -m py_compile scripts/camera_initial_pose.py scripts/gazebo_camera_from_extrinsic.py scripts/place_world_camera scripts/camera_contract_publisher.py scripts/camera_peer.py scripts/camera_contract_test.py test/test_place_world_camera.py test/test_world_camera_profiles.py .xgc2/scripts/xgc2_artifact_manifest.py
python3 test/static_product_contract.py
python3 test/test_world_camera_profiles.py
python3 test/test_place_world_camera.py
python3 test/test_camera_initial_pose.py
python3 test/test_camera_launch_pose.py
python3 test/test_camera_frozen_context.py
python3 test/test_camera_extrinsic_update.py
scripts/place_world_camera --help >/dev/null
test -x scripts/place_world_camera
test -x scripts/gazebo_camera_from_extrinsic.py

required=(
  .github/workflows/ci.yml .github/workflows/release.yml .xgc2/product.yml
  .xgc2/scripts/build_debs_in_docker.sh .xgc2/scripts/check_installed_packages.sh
  .xgc2/scripts/check_package_compliance.sh .xgc2/scripts/package_debs.sh
  CMakeLists.txt LICENSE LICENSES/BSD-3-Clause.txt README.md package.xml
  docs/encoded_camera_recording.md docs/source_control.md
  launch/static_camera.launch launch/camera_ar_rviz.launch
  scripts/place_world_camera scripts/camera_contract_publisher.py scripts/camera_peer.py
  urdf/fixed_rgb_camera.urdf.xacro config/extrinsic_markers_vrpn.yaml
  config/world_camera_profiles.yaml
  test/static_camera_contract.test
  test/static_product_contract.py
  test/test_world_camera_profiles.py test/test_place_world_camera.py
  test/placement_reference/base_launch.json test/placement_reference/profiles.yaml
)
for path in "${required[@]}"; do test -f "${path}" || { echo "Missing ${path}" >&2; exit 1; }; done

grep -q 'id: xgc-gazebo-classic-camera' .xgc2/product.yml
grep -Eq '^version: [0-9]+\.[0-9]+\.[0-9]+-[0-9]+$' .xgc2/product.yml
python3 - <<'PY'
import yaml
with open('.xgc2/product.yml') as stream:
    product = yaml.safe_load(stream)
assert product['version'] == product['release']['apt_versions']['focal']
PY
grep -q 'PACKAGE="ros-noetic-xgc-gazebo-sim-camera"' .xgc2/scripts/package_debs.sh
grep -q 'PLUGIN="${PREFIX}/lib/libxgc_gazebo_media_camera.so"' .xgc2/scripts/package_debs.sh
grep -q '<name>gazebo_sim_camera</name>' package.xml
grep -q '<exec_depend>python3-yaml</exec_depend>' package.xml
grep -q '<exec_depend>rospy</exec_depend>' package.xml
grep -q '<depend>foxglove_msgs</depend>' package.xml
grep -q '<depend>xgc_camera_msgs</depend>' package.xml
grep -q '^Depends: libgl1, python3-yaml, ros-noetic-foxglove-msgs,' .xgc2/scripts/package_debs.sh
grep -q 'ros-noetic-xgc-camera-msgs (>= 2.0.0-4)' .xgc2/scripts/package_debs.sh

for xml in launch/*.launch test/*.test; do xmllint --noout "${xml}"; done
# Direct expansion exercises every declared default.  This specifically guards
# against root-element substitutions that are evaluated before <xacro:arg>.
/opt/ros/noetic/bin/xacro urdf/fixed_rgb_camera.urdf.xacro \
  media_control_endpoint:=/granted/media.sock media_control_target_id:=package-contract media_rtp_port:=26417 >/dev/null

# Verify a named profile and explicit per-field model overrides.
/opt/ros/noetic/bin/xacro urdf/fixed_rgb_camera.urdf.xacro camera_profile:=world_wide_4k30_110 \
  media_control_endpoint:=/granted/media.sock media_control_target_id:=package-contract media_rtp_port:=26417 >/dev/null
/opt/ros/noetic/bin/xacro urdf/fixed_rgb_camera.urdf.xacro model_name:=test_camera camera_link_frame:=usb_cam_link optical_frame:=usb_cam_optical_frame width:=320 height:=240 fps:=10 hfov_degrees:=110 near_clip:=0.05 far_clip:=20 noise_stddev:=0 \
  media_control_endpoint:=/granted/media.sock media_control_target_id:=package-contract media_rtp_port:=26417 >/dev/null
test -s LICENSE
test -s LICENSES/BSD-3-Clause.txt
grep -Fq 'usr/share/doc/${PACKAGE}/copyright' .xgc2/scripts/package_debs.sh
grep -Fq 'MIT License' .xgc2/scripts/check_installed_packages.sh
echo "Package compliance checks passed"
