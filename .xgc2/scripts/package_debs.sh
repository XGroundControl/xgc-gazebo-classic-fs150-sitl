#!/usr/bin/env bash
set -euo pipefail

INSTALL_ROOT=""
OUTPUT_DIR=""
ROS_DISTRO="${ROS_DISTRO:-noetic}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

product_version() {
  local descriptor="${REPO_ROOT}/.xgc2/product.yml"
  [[ -f "$descriptor" ]] || descriptor="${REPO_ROOT}/.xgc2/release.yml"
  awk -F': *' '/^version:[[:space:]]*/ {print $2; exit}' "$descriptor"
}

VERSION="${PACKAGE_VERSION:-$(product_version)}"
PACKAGE="ros-${ROS_DISTRO}-xgc-gazebo-sim-fs150-sitl"
ROS_PACKAGE="gazebo_sim_fs150_sitl"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --install-root)
      INSTALL_ROOT="$2"
      shift 2
      ;;
    --output-dir)
      OUTPUT_DIR="$2"
      shift 2
      ;;
    *)
      echo "unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

if [[ -z "${INSTALL_ROOT}" || -z "${OUTPUT_DIR}" ]]; then
  echo "--install-root and --output-dir are required" >&2
  exit 1
fi

if [[ -z "${VERSION}" ]]; then
  echo "package version is missing" >&2
  exit 1
fi

ARCH="$(dpkg --print-architecture)"
PREFIX="/opt/ros/${ROS_DISTRO}"
PREFIX_ROOT="${INSTALL_ROOT}${PREFIX}"
BUILD_DIR="$(mktemp -d)"

cleanup() {
  rm -rf "${BUILD_DIR}"
}
trap cleanup EXIT

mkdir -p "${OUTPUT_DIR}"
rm -f "${OUTPUT_DIR}"/*.deb

copy_path() {
  local src="$1"
  local dst_root="$2"
  if [[ -e "${src}" ]]; then
    mkdir -p "${dst_root}$(dirname "${src#${INSTALL_ROOT}}")"
    cp -a "${src}" "${dst_root}${src#${INSTALL_ROOT}}"
  fi
}

pkg_root="${BUILD_DIR}/${PACKAGE}"
mkdir -p "${pkg_root}"

copy_path "${PREFIX_ROOT}/share/${ROS_PACKAGE}" "${pkg_root}"
copy_path "${PREFIX_ROOT}/lib/${ROS_PACKAGE}" "${pkg_root}"

so=libxgc2_fs150_rotor_visual.so
test -s "${PREFIX_ROOT}/lib/$so"
copy_path "${PREFIX_ROOT}/lib/$so" "${pkg_root}"
meta="$BUILD_DIR/shlibs"
mkdir -p "$meta/debian"
printf 'Source: xgc-fs150-sitl\n\nPackage: %s\nArchitecture: any\n' "$PACKAGE" > "$meta/debian/control"
native_deps=$(cd "$meta" && dpkg-shlibdeps -O -e"$pkg_root$PREFIX/lib/$so")
native_deps="${native_deps#shlibs:Depends=}"
[[ "$native_deps" == *libgazebo11* ]] || { echo "Missing rotor plugin Gazebo dependency" >&2; exit 1; }
if find "$pkg_root" \( -name '*.px4' -o -name '*.pdf' -o -name '*.csv' -o -name '*.pyc' -o -name firmware -o -name reports \) -print -quit | grep -q .; then
  echo 'Unexpected non-runtime file in FS150 simulation payload' >&2
  exit 1
fi
for definition in mavros-px4-sitl px4-sitl-fs150; do
  install -D -m 0644 "${REPO_ROOT}/process-definitions/${definition}.json" \
    "${pkg_root}/usr/share/xgc2/process-definitions/${definition}.json"
done

mkdir -p "${pkg_root}/DEBIAN" "${pkg_root}/usr/share/doc/${PACKAGE}"
cat > "${pkg_root}/DEBIAN/control" <<EOF
Package: ${PACKAGE}
Version: ${VERSION}
Section: misc
Priority: optional
Architecture: ${ARCH}
Conflicts: ${PACKAGE/-xgc-/-xgc2-}
Replaces: ${PACKAGE/-xgc-/-xgc2-}
Maintainer: XGroundControl Maintainers <apt@xgroundcontrol.com>
Depends: ${native_deps}, ros-${ROS_DISTRO}-xgc-simple-lidar (>= 1.4.1-4), python3, ros-${ROS_DISTRO}-gazebo-plugins, ros-${ROS_DISTRO}-xgc-fs150-description (>= 0.1.0-11), ros-${ROS_DISTRO}-roslaunch, ros-${ROS_DISTRO}-xacro, ros-${ROS_DISTRO}-mavros, ros-${ROS_DISTRO}-xgc-gazebo-sim-px4-1-12 (>= 1.12.3-16)
Description: FS150 PX4 1.12 iris SITL wrapper with package-owned Gazebo meshes and RViz URDF
EOF
printf 'xgc-gazebo-classic-fs150-sitl package\n' > "${pkg_root}/usr/share/doc/${PACKAGE}/README"
for text in NOTICE LICENSE LICENSES/PX4-BSD.txt; do
  test -s "$REPO_ROOT/$text"
  cat "$REPO_ROOT/$text"
  printf '\n'
done > "$pkg_root/usr/share/doc/$PACKAGE/copyright"
chmod 0755 "${pkg_root}/DEBIAN"

fakeroot dpkg-deb --build "${pkg_root}" "${OUTPUT_DIR}/${PACKAGE}_${VERSION}_${ARCH}.deb" >/dev/null
find "${OUTPUT_DIR}" -maxdepth 1 -type f -name '*.deb' -print | sort
