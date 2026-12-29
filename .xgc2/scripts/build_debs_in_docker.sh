#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
DOCKER_IMAGE="${DOCKER_IMAGE:-ghcr.io/xgc-team/xgc2-images/xgc2-build-focal-full-noetic:1.0.11@sha256:6b1d4d63de788034a79c7e5531f93a48e25aaf0e62a8f839d7adcc37d438c99c}"
WORK_DIR="${WORK_DIR:-${REPO_ROOT}/.work/docker}"
OUTPUT_DIR="${OUTPUT_DIR:-${REPO_ROOT}/debs}"
INSTALL_CHECK="${INSTALL_CHECK:-true}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --image) DOCKER_IMAGE="$2"; shift 2 ;;
    --work-dir) WORK_DIR="$2"; shift 2 ;;
    --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
    --skip-install-check) INSTALL_CHECK=false; shift ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done
mkdir -p "${WORK_DIR}" "${OUTPUT_DIR}"
codec_mount=()
if [[ -n "${XGC2_NV_CODEC_HEADERS_ARCHIVE:-}" ]]; then
  archive="$(realpath -e "${XGC2_NV_CODEC_HEADERS_ARCHIVE}")"
  [[ -f "$archive" && -r "$archive" ]] || { echo "Unreadable NV codec headers archive" >&2; exit 2; }
  codec_mount=(-v "$archive:/workspace/nv-codec-headers.tar.gz:ro"
               -e XGC2_NV_CODEC_HEADERS_ARCHIVE=/workspace/nv-codec-headers.tar.gz)
fi
docker pull "${DOCKER_IMAGE}"
docker run --rm \
  -e DEBIAN_FRONTEND=noninteractive \
  -e INSTALL_CHECK="${INSTALL_CHECK}" \
  -e XGC2_DEPENDENCY_SET_DIGEST \
  -e XGC2_APT_SOURCE_URL \
  -e XGC2_APT_OVERLAY_URL="${XGC2_APT_OVERLAY_URL:-}" \
  -v "${REPO_ROOT}:/workspace/repo:ro" \
  -v "${WORK_DIR}:/workspace/work" \
  -v "${OUTPUT_DIR}:/workspace/out" \
  "${codec_mount[@]}" \
  "${DOCKER_IMAGE}" bash -lc '
    set -euo pipefail

    bash /workspace/repo/.xgc2/scripts/product-apt.sh focal
    apt-get -o APT::Update::Error-Mode=any update
    sdk=/workspace/repo/.xgc2/scripts/sdk-version.sh
    cpp="$(bash "$sdk" libxgc-xrpc-dev focal)"
    python="$(bash "$sdk" python3-xgc-xrpc focal)"
    messages="$(bash "$sdk" ros-noetic-xgc-camera-msgs focal)"
    contract="$(bash "$sdk" python3-xgc-camera-contract focal)"
    context="$(bash "$sdk" ros-noetic-xgc-camera-context focal)"
    scene="$(bash "$sdk" ros-noetic-xgc-gazebo-scene focal)"
    apt-get install -y --no-install-recommends \
      "libxgc-xrpc-dev=$cpp" "python3-xgc-xrpc=$python" \
      "ros-noetic-xgc-camera-msgs=$messages" \
      "python3-xgc-camera-contract=$contract" \
      "ros-noetic-xgc-camera-context=$context" \
      "ros-noetic-xgc-gazebo-scene=$scene"
    scene_version="$(dpkg-query -W -f '\''${Version}'\'' ros-noetic-xgc-gazebo-scene)"
    dpkg --compare-versions "${scene_version}" ge 1.5.0-16
    set +u
    source /opt/ros/noetic/setup.bash
    set -u
    bash /workspace/repo/.xgc2/scripts/check_package_compliance.sh
    rm -rf /workspace/work/src /workspace/work/build /workspace/work/devel /workspace/work/install-root
    mkdir -p /workspace/work/src/gazebo-camera
    rsync -a --delete --exclude=.git --exclude=.ci --exclude=.work --exclude=debs /workspace/repo/ /workspace/work/src/gazebo-camera/
    cd /workspace/work
    set +u
    source /opt/ros/noetic/setup.bash
    set -u
    catkin_make -j2 -DPYTHON_EXECUTABLE=/usr/lib/xgc/xrpc/python/bin/python3 \
      -DNOSETESTS="/usr/lib/xgc/xrpc/python/bin/python3 /usr/bin/nosetests3"
    # The Python tests import the just-built scripts through the source overlay.
    set +u
    source /workspace/work/devel/setup.bash
    set -u
    LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s "-screen 0 1280x720x24" \
      catkin_make -j2 run_tests_gazebo_sim_camera
    catkin_test_results
    camera_bin=/workspace/work/devel/lib/gazebo_sim_camera
    "$camera_bin/camera_source_control_test"
    XGC_MASTER_FIXTURE="$camera_bin/ros_master_fixture" \
      /usr/lib/xgc/xrpc/python/bin/python3 -B /workspace/repo/test/test_ros_master_start_order.py
    DESTDIR=/workspace/work/install-root catkin_make -j2 install -DCMAKE_INSTALL_PREFIX=/opt/ros/noetic -DCATKIN_ENABLE_TESTING=OFF
    /workspace/repo/.xgc2/scripts/package_debs.sh --install-root /workspace/work/install-root --output-dir /workspace/out
    if [[ "${INSTALL_CHECK}" == true ]]; then
      apt-get install -y --no-install-recommends /workspace/out/ros-noetic-xgc-gazebo-sim-camera_*.deb
      SELECTED_PYTHON=/usr/lib/xgc/xrpc/python/bin/python3 /workspace/repo/.xgc2/scripts/check_installed_packages.sh
    fi
  '
find "${OUTPUT_DIR}" -maxdepth 1 -name '*.deb' -type f -print
