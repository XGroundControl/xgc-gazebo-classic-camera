#!/usr/bin/env bash
set -euo pipefail

INSTALL_ROOT=""
OUTPUT_DIR=""
ROS_DISTRO="${ROS_DISTRO:-noetic}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PACKAGE="ros-noetic-xgc-gazebo-sim-camera"
MAINTAINER="XGroundControl Maintainers <apt@xgroundcontrol.com>"
ROS_PACKAGE="gazebo_sim_camera"
VERSION="$(awk -F': *' '/^version:/ {print $2; exit}' "${REPO_ROOT}/.xgc2/product.yml")"
VERSION="${PACKAGE_VERSION:-${VERSION}}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --install-root) INSTALL_ROOT="$2"; shift 2 ;;
    --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done
[[ -n "${INSTALL_ROOT}" && -n "${OUTPUT_DIR}" ]] || { echo "--install-root and --output-dir are required" >&2; exit 1; }

MIT_LICENSE="${REPO_ROOT}/LICENSE"
BSD_LICENSE="${REPO_ROOT}/LICENSES/BSD-3-Clause.txt"
test -s "${MIT_LICENSE}" || { echo "missing or empty license file: ${MIT_LICENSE}" >&2; exit 1; }
test -s "${BSD_LICENSE}" || { echo "missing or empty license file: ${BSD_LICENSE}" >&2; exit 1; }

format_dep5_text() {
  tr -d '\r' <"$1" | sed -e 's/^[[:space:]]*$/./' -e 's/^/ /'
}

ARCH="$(dpkg --print-architecture)"
PREFIX="/opt/ros/${ROS_DISTRO}"
PKG_ROOT="$(mktemp -d)"
trap 'rm -rf "${PKG_ROOT}"' EXIT
mkdir -p "${OUTPUT_DIR}" "${PKG_ROOT}/DEBIAN" "${PKG_ROOT}/usr/share/doc/${PACKAGE}"
rm -f "${OUTPUT_DIR}"/*.deb

for relative in "share/${ROS_PACKAGE}" "lib/${ROS_PACKAGE}"; do
  source_path="${INSTALL_ROOT}${PREFIX}/${relative}"
  test -e "${source_path}" || {
    echo "missing installed ROS package path: ${source_path}" >&2
    exit 1
  }
  mkdir -p "${PKG_ROOT}${PREFIX}/$(dirname "${relative}")"
  cp -a "${source_path}" "${PKG_ROOT}${PREFIX}/$(dirname "${relative}")/"
done

PLUGIN="${PREFIX}/lib/libxgc_gazebo_media_camera.so"
PLUGIN_SOURCE="${INSTALL_ROOT}${PLUGIN}"
test -f "${PLUGIN_SOURCE}" || {
  echo "missing installed Gazebo media camera plugin: ${PLUGIN_SOURCE}" >&2
  exit 1
}
mkdir -p "${PKG_ROOT}$(dirname "${PLUGIN}")"
cp -a "${PLUGIN_SOURCE}" "${PKG_ROOT}${PLUGIN}"

install -D -m 0644 "${REPO_ROOT}/process-definitions/gazebo-static-camera.json" \
  "${PKG_ROOT}/usr/share/xgc2/process-definitions/gazebo-static-camera.json"

# Resolve native runtime ABI requirements from this exact installed artifact.
mkdir -p "${PKG_ROOT}/debian"
printf 'Source: xgc-gazebo-classic-camera\nSection: misc\nPriority: optional\nMaintainer: %s\n\nPackage: %s\nArchitecture: any\nDescription: XGC2 camera source\n' "$MAINTAINER" "${PACKAGE}" >"${PKG_ROOT}/debian/control"
NATIVE_DEPENDS="$(cd "${PKG_ROOT}" && dpkg-shlibdeps -O -e"${PKG_ROOT}${PLUGIN}")"
NATIVE_DEPENDS="${NATIVE_DEPENDS#shlibs:Depends=}"
[[ -n "${NATIVE_DEPENDS}" ]] || { echo 'missing native dependency evidence' >&2; exit 1; }
for dependency in libglew2.1 libjpeg8 libxgc-xrpc3; do
  [[ ", $NATIVE_DEPENDS, " == *", $dependency ("* || ", $NATIVE_DEPENDS, " == *", $dependency, "* ]] ||
    { echo "Missing native dependency: $dependency" >&2; exit 1; }
done
rm -r "${PKG_ROOT}/debian"

cat >"${PKG_ROOT}/DEBIAN/control" <<EOF
Package: ${PACKAGE}
Version: ${VERSION}
Section: misc
Priority: optional
Architecture: ${ARCH}
Conflicts: ${PACKAGE/-xgc-/-xgc2-}
Replaces: ${PACKAGE/-xgc-/-xgc2-}
Maintainer: ${MAINTAINER}
Depends: libgl1, python3-yaml, ros-noetic-foxglove-msgs, ros-noetic-roscpp, ros-noetic-xgc-gazebo-scene (>= 1.5.0-16), ros-noetic-rospy, ros-noetic-roslaunch, ros-noetic-std-msgs, ros-noetic-sensor-msgs, ros-noetic-geometry-msgs, ros-noetic-tf2-msgs, ros-noetic-tf, ros-noetic-xacro, ros-noetic-xgc-camera-msgs (>= 2.0.0-4), python3-xgc-camera-contract (>= 1.0.0-3), ros-noetic-xgc-camera-context (>= 1.0.0-3), python3-xgc-xrpc (>= 0.2.1-9~focal), ${NATIVE_DEPENDS}
Suggests: ros-noetic-rviz
Description: Gazebo Classic fixed-site RGB camera
EOF

{
  printf 'Format: https://www.debian.org/doc/packaging-manuals/copyright-format/1.0/\n'
  printf 'Upstream-Name: gazebo_sim_camera\n'
  printf 'Source: https://github.com/XGroundControl/xgc-gazebo-classic-camera\n'
  printf '\n'
  printf 'Files: *\n'
  printf 'Copyright: 2026 XGC2\n'
  printf 'Comment: Compile-time header dependency FFmpeg/nv-codec-headers (tag n13.0.19.0,\n'
  printf ' ffnvcodec/nvEncodeAPI.h, Expat/MIT license) is not packaged into this Debian\n'
  printf ' archive. At runtime the plugin loads the host system driver library\n'
  printf ' libnvidia-encode.so.1 dynamically via dlopen() and does not bundle or\n'
  printf ' redistribute it. The optional CUDA/nvJPEG backend is disabled by default\n'
  printf ' (XGC_BUILD_NVJPEG_BACKEND=OFF), and this package contains no NVIDIA, CUDA, or\n'
  printf ' nvJPEG binary libraries.\n'
  printf 'License: MIT\n'
  format_dep5_text "${MIT_LICENSE}"
  printf '\n'
  printf 'Files: scripts/camera_initial_pose.py\n'
  printf ' scripts/gazebo_camera_from_extrinsic.py\n'
  printf ' launch/static_camera.launch\n'
  printf 'Copyright: 2026, XGC2 contributors\n'
  printf 'License: BSD-3-Clause\n'
  format_dep5_text "${BSD_LICENSE}"
  printf '\nLicense: MIT-nvEncodeAPI\n'
  format_dep5_text "$REPO_ROOT/LICENSES/nvEncodeAPI-MIT.txt"
} >"${PKG_ROOT}/usr/share/doc/${PACKAGE}/copyright"
find "${PKG_ROOT}" -type d -exec chmod 0755 {} +
find "${PKG_ROOT}" -type f -exec chmod 0644 {} +
if [[ -d "${PKG_ROOT}${PREFIX}/lib/${ROS_PACKAGE}" ]]; then
  find "${PKG_ROOT}${PREFIX}/lib/${ROS_PACKAGE}" -type f -exec chmod 0755 {} +
fi
chmod 0755 "${PKG_ROOT}/DEBIAN"
fakeroot dpkg-deb --build "${PKG_ROOT}" "${OUTPUT_DIR}/${PACKAGE}_${VERSION}_${ARCH}.deb" >/dev/null
find "${OUTPUT_DIR}" -maxdepth 1 -name '*.deb' -type f -print
