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
    --image)
      DOCKER_IMAGE="$2"
      shift 2
      ;;
    --work-dir)
      WORK_DIR="$2"
      shift 2
      ;;
    --output-dir)
      OUTPUT_DIR="$2"
      shift 2
      ;;
    --skip-install-check)
      INSTALL_CHECK=false
      shift
      ;;
    *)
      echo "unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

mkdir -p "${WORK_DIR}" "${OUTPUT_DIR}"

docker pull "${DOCKER_IMAGE}"
docker run --rm \
  -e XGC2_DEPENDENCY_SET_DIGEST="${XGC2_DEPENDENCY_SET_DIGEST:-}" \
  -e SOURCE_DATE_EPOCH \
  -e XGC2_APT_SOURCE_URL \
  -e XGC2_APT_OVERLAY_URL="${XGC2_APT_OVERLAY_URL:-}" \
  -e DEBIAN_FRONTEND=noninteractive \
  -e INSTALL_CHECK="${INSTALL_CHECK}" \
  -v "${REPO_ROOT}:/workspace/fs150-sitl:ro" \
  -v "${WORK_DIR}:/workspace/work" \
  -v "${OUTPUT_DIR}:/workspace/out" \
  "${DOCKER_IMAGE}" \
  bash -lc '
    set -euo pipefail

    export DEBIAN_FRONTEND=noninteractive SETUPTOOLS_USE_DISTUTILS=stdlib
    rm -rf /workspace/work/src /workspace/work/build /workspace/work/devel /workspace/work/install-root
    mkdir -p /workspace/work/src/gazebo_sim_fs150_sitl
    rsync -a --delete --exclude=.git --exclude=.work --exclude=.ci --exclude=debs /workspace/fs150-sitl/ /workspace/work/src/gazebo_sim_fs150_sitl/

    cd /workspace/work/src/gazebo_sim_fs150_sitl
    python3 -m py_compile scripts/generate_fs150_sitl_params.py
    python3 scripts/test_generate_native_flight_model.py
    python3 test/test_launch_ports.py
    scripts/generate_fs150_sitl_params.py \
      --source config/sitl_profile.params \
      --output /workspace/work/sitl.params \
      --selection-report /workspace/work/sitl.selection.csv \
      --no-runtime-baseline
    cmp /workspace/work/sitl.params config/generated/fs150-sitl.params

    cd /workspace/work
    # Noetic environment hooks read unset optional ROS variables.
    set +u
    source /opt/ros/noetic/setup.bash
    set -u
    DESTDIR=/workspace/work/install-root catkin_make -j2 -l2 install \
      -DCMAKE_INSTALL_PREFIX=/opt/ros/noetic \
      -DCATKIN_ENABLE_TESTING=OFF

    /workspace/fs150-sitl/.xgc2/scripts/package_debs.sh \
      --install-root /workspace/work/install-root \
      --output-dir /workspace/out

    if [[ "${INSTALL_CHECK}" == "true" ]]; then
      bash /workspace/fs150-sitl/.xgc2/scripts/product-apt.sh focal
      apt-get update -o Dir::Etc::sourcelist=sources.list.d/xgc2.list -o Dir::Etc::sourceparts=""
      apt-get install -y --no-install-recommends \
        ros-noetic-xgc-simple-lidar \
        /workspace/out/*.deb
      /workspace/fs150-sitl/.xgc2/scripts/check_installed_packages.sh
      python3 -m unittest discover -s /workspace/fs150-sitl/test -p "test_*assets.py" -v
      python3 -m unittest discover -s /workspace/fs150-sitl/test -p "test_model_plugins.py" -v
      python3 -m unittest discover -s /workspace/fs150-sitl/test -p "test_mavros_parameters.py" -v
      python3 -m unittest discover -s /workspace/fs150-sitl/test -p "test_process_startup_vectors.py" -v
      python3 -m unittest discover -s /workspace/fs150-sitl/test -p "test_render_cache.py" -v
    fi
  '

echo "Debian package output:"
find "${OUTPUT_DIR}" -maxdepth 1 -type f -name "*.deb" -print | sort
