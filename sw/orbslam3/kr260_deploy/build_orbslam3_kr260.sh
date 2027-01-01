#!/usr/bin/env bash
# Build CPU-only ORB-SLAM3 locally inside $HOME/vslam_ws on Kria KR260 Ubuntu (ARM64).
# Installs Pangolin into $WS_DIR/local (zero /usr/local pollution; removable with rm -rf).
# Only uses sudo if Ubuntu apt dev packages are missing (set SKIP_APT=1 to skip apt).
set -euo pipefail

WS_DIR="${WS_DIR:-$HOME/vslam_ws}"
PREFIX_DIR="${PREFIX_DIR:-${WS_DIR}/local}"
JOBS="${JOBS:-2}"  # Keep <= 2 on 4 GB KR260 unless swap is enabled
WITH_VIEWER="${WITH_VIEWER:-0}"
SKIP_APT="${SKIP_APT:-0}"

REQ_PKGS=(
    build-essential cmake git pkg-config
    libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev
    libgl1-mesa-dev libglew-dev libepoxy-dev
)

if [[ "$SKIP_APT" == "1" ]]; then
    echo "[1/5] SKIP_APT=1: skipping apt dependency check."
else
    MISSING=()
    for pkg in "${REQ_PKGS[@]}"; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            MISSING+=("$pkg")
        fi
    done
    if [[ "${#MISSING[@]}" -eq 0 ]]; then
        echo "[1/5] All required Ubuntu apt packages already installed (no sudo needed)."
    else
        echo "[1/5] Missing Ubuntu packages: ${MISSING[*]}"
        echo "      Installing via sudo apt-get..."
        sudo apt-get update
        sudo apt-get install -y "${MISSING[@]}"
    fi
fi

mkdir -p "$WS_DIR" "$PREFIX_DIR"
cd "$WS_DIR"

if [[ ! -d "${WS_DIR}/Pangolin" ]]; then
    echo "[2/5] Cloning & building Pangolin v0.6 into local prefix ${PREFIX_DIR}..."
    git clone --depth 1 --branch v0.6 https://github.com/stevenlovegrove/Pangolin.git
    cmake -S Pangolin -B Pangolin/build \
        -DCMAKE_INSTALL_PREFIX="${PREFIX_DIR}" \
        -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF
    cmake --build Pangolin/build -j"${JOBS}"
    cmake --install Pangolin/build
else
    echo "[2/5] Pangolin already exists at ${WS_DIR}/Pangolin (skipping clone)."
    if [[ ! -d "${PREFIX_DIR}/lib/cmake/Pangolin" ]]; then
        cmake -S Pangolin -B Pangolin/build \
            -DCMAKE_INSTALL_PREFIX="${PREFIX_DIR}" \
            -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF
        cmake --build Pangolin/build -j"${JOBS}"
        cmake --install Pangolin/build
    fi
fi

if [[ ! -d "${WS_DIR}/ORB_SLAM3" ]]; then
    echo "[3/5] Cloning ORB_SLAM3 into ${WS_DIR}/ORB_SLAM3..."
    git clone --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3.git
else
    echo "[3/5] ORB_SLAM3 already exists at ${WS_DIR}/ORB_SLAM3 (skipping clone)."
fi

cd "${WS_DIR}/ORB_SLAM3"

ARCH="$(uname -m)"
if [[ "$ARCH" == "aarch64" ]]; then
    echo "[4/5] Patching CMakeLists for ARM64 Cortex-A53 (-march=native -> -O3 -mcpu=cortex-a53, C++14)..."
    find . -name 'CMakeLists.txt' -print0 | xargs -0 sed -i 's/-march=native/-O3 -mcpu=cortex-a53/g'
else
    echo "[4/5] Patching CMakeLists for ${ARCH} (-O3 -march=native, C++14)..."
    find . -name 'CMakeLists.txt' -print0 | xargs -0 sed -i 's/-march=native/-O3 -march=native/g'
fi
find . -name 'CMakeLists.txt' -print0 | xargs -0 sed -i 's/-std=c++11/-std=c++14/g'

echo "[5/5] Building ORB_SLAM3 (jobs=${JOBS}, local Pangolin=${PREFIX_DIR})..."
if [[ ! -f Vocabulary/ORBvoc.txt && -f Vocabulary/ORBvoc.txt.tar.gz ]]; then
    tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
fi

for tp in Thirdparty/DBoW2 Thirdparty/g2o Thirdparty/Sophus; do
    cmake -S "$tp" -B "$tp/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$tp/build" -j"${JOBS}"
done

cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="${PREFIX_DIR}" \
    -DCMAKE_BUILD_RPATH="${PREFIX_DIR}/lib"
cmake --build build -j"${JOBS}"

echo ""
echo "[OK] ORB_SLAM3 built cleanly inside ${WS_DIR} (local libs in ${PREFIX_DIR}; remove anytime with: rm -rf ${WS_DIR})."
echo "     Runtime note: if launching binaries outside build/, add: export LD_LIBRARY_PATH=\"${PREFIX_DIR}/lib:\$LD_LIBRARY_PATH\""
echo "Next: benchmark CPU-only ORB-SLAM3 on a 640x480 sequence using:"
echo "  sw/orbslam3/kr260_mono_orbslam3.yaml (ORBextractor.nLevels: 4)"
