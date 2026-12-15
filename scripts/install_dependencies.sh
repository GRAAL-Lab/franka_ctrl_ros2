#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: $0 [--sim-only]"
    echo "Install dependencies on Ubuntu 20.04 (ROS 2 Foxy) or Ubuntu 24.04 (ROS 2 Jazzy)."
    echo "  --sim-only  Skip libfranka."
}

install_franka=true
case "${1:-}" in
    --help|-h) usage; exit 0 ;;
    --sim-only) install_franka=false; shift ;;
esac
if (( $# != 0 )); then
    usage >&2
    exit 2
fi

source /etc/os-release
case "${ID:-}:${VERSION_ID:-}" in
    ubuntu:20.04) ros_distro=foxy ;;
    ubuntu:24.04) ros_distro=jazzy ;;
    *)
        echo "This installer supports Ubuntu 20.04 (Foxy) and 24.04 (Jazzy)." >&2
        exit 1
        ;;
esac
if (( EUID == 0 )); then
    echo "Run this script as your regular user. It calls sudo when needed." >&2
    exit 1
fi

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
work_dir=$(mktemp -d)
trap 'rm -rf -- "$work_dir"' EXIT

echo "Setting up Ubuntu and ROS 2 package sources"
sudo apt-get update
sudo apt-get install -y ca-certificates curl software-properties-common
sudo add-apt-repository --yes --no-update universe

if ! apt-cache show "ros-${ros_distro}-ros-base" >/dev/null 2>&1; then
    ros_apt_releases=https://github.com/ros-infrastructure/ros-apt-source/releases
    release_url=$(curl -fsSL -o /dev/null -w '%{url_effective}' "$ros_apt_releases/latest")
    release_version=${release_url##*/}
    curl -fsSL -o "$work_dir/ros2-apt-source.deb" \
        "$ros_apt_releases/download/$release_version/ros2-apt-source_$release_version.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i "$work_dir/ros2-apt-source.deb"
fi

sudo apt-get update
sudo apt-get install -y build-essential cmake git lsb-release pkg-config \
    python3-colcon-common-extensions python3-rosdep "ros-${ros_distro}-ros-base"

echo "Installing dependencies from the ROS package manifests"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep_flags=(--rosdistro "$ros_distro")
if [[ "$ros_distro" == foxy ]]; then
    rosdep_flags+=(--include-eol-distros)
fi
rosdep update "${rosdep_flags[@]}"
# These dependencies are installed from source below.
rosdep install --from-paths "$repo_dir" --ignore-src --rosdistro "$ros_distro" -y \
    --skip-keys 'libfranka rml fsm ctrl_toolbox tpik ikcl'

if [[ "$ros_distro" == foxy ]]; then
    echo "Building the GRAAL libraries used by FER on Ubuntu 20.04"
    sudo apt-get install -y libeigen3-dev libconfig++-dev libgeographic-dev
    for lib in rml fsm ctrl_toolbox tpik ikcl; do
        git clone --depth 1 "https://github.com/GRAAL-Lab/$lib.git" "$work_dir/$lib"
        if [[ "$lib" == ctrl_toolbox ]]; then
            # Focal's GeographicLib 1.x is packaged as libGeographic.so.
            sed -i 's/^target_link_libraries(ctrl_toolbox rml GeographicLib)$/target_link_libraries(ctrl_toolbox rml Geographic)/' \
                "$work_dir/$lib/CMakeLists.txt"
        fi
        cmake -S "$work_dir/$lib" -B "$work_dir/$lib-build" -DCMAKE_INSTALL_PREFIX=/usr/local
        cmake --build "$work_dir/$lib-build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
        sudo cmake --install "$work_dir/$lib-build"
    done
else
    echo "Installing GRAAL libraries with the upstream HTTPS installer"
    git clone --depth 1 --branch main https://github.com/GRAAL-Lab/graal_utils.git \
        "$work_dir/graal_utils"
    bash -e "$work_dir/graal_utils/scripts/install_update_graal_libs_https.sh"
fi

if "$install_franka"; then
    franka_version=0.9.2
    echo "Building and installing libfranka $franka_version"
    # libfranka links Poco Net and Foundation and uses Eigen headers.
    sudo apt-get install -y libpoco-dev libeigen3-dev
    git -c advice.detachedHead=false clone --depth 1 --branch "$franka_version" \
        --recurse-submodules https://github.com/frankarobotics/libfranka.git \
        "$work_dir/libfranka"
    cmake -S "$work_dir/libfranka" -B "$work_dir/libfranka-build" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
    cmake --build "$work_dir/libfranka-build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
    sudo cmake --install "$work_dir/libfranka-build"
fi

sudo ldconfig
echo "Dependencies installed. Source /opt/ros/$ros_distro/setup.bash before building."
