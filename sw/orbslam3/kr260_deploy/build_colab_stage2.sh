#!/usr/bin/env bash
# Build Stage 2 full native C++17 ORB_SLAM3 (Colab CPU PS) + CUDA GPU PL
# plugin (build/libvslam_cuda_pl.so) on Google Colab (Ubuntu x86_64 + CUDA).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
WS_DIR="${WS_DIR:-/content/vslam_ws}"
PREFIX_DIR="${PREFIX_DIR:-${WS_DIR}/local}"
JOBS="${JOBS:-2}"
SKIP_APT="${SKIP_APT:-0}"

REQ_PKGS=(
    build-essential cmake git pkg-config
    libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev
    libgl1-mesa-dev libglew-dev libepoxy-dev
)

if [[ "$SKIP_APT" != "1" ]]; then
    MISSING=()
    for pkg in "${REQ_PKGS[@]}"; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            MISSING+=("$pkg")
        fi
    done
    if [[ "${#MISSING[@]}" -gt 0 ]]; then
        echo "[1/6] Installing missing apt packages: ${MISSING[*]}"
        apt-get update -qq
        DEBIAN_FRONTEND=noninteractive apt-get install -y -qq "${MISSING[@]}"
    else
        echo "[1/6] All required apt packages already installed."
    fi
else
    echo "[1/6] SKIP_APT=1: skipping apt check."
fi

mkdir -p "$WS_DIR" "$PREFIX_DIR"
cd "$WS_DIR"

if [[ ! -d "${PREFIX_DIR}/lib/cmake/Pangolin" ]]; then
    echo "[2/6] Building headless Pangolin v0.6 into ${PREFIX_DIR}..."
    if [[ ! -d "${WS_DIR}/Pangolin" ]]; then
        git clone --depth 1 --branch v0.6 https://github.com/stevenlovegrove/Pangolin.git
    fi
    rm -rf Pangolin/build
    cmake -S Pangolin -B Pangolin/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="${PREFIX_DIR}" \
        -DCMAKE_CXX_FLAGS="-include limits -include cstdint" \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_TESTS=OFF \
        -DBUILD_TOOLS=OFF \
        -DOpenGL_GL_PREFERENCE=LEGACY \
        -DBUILD_PANGOLIN_FFMPEG=OFF \
        -DBUILD_PANGOLIN_PYTHON=OFF \
        -DBUILD_PANGOLIN_LIBDC1394=OFF \
        -DBUILD_PANGOLIN_V4L=OFF
    cmake --build Pangolin/build -j"${JOBS}"
    cmake --install Pangolin/build
else
    echo "[2/6] Pangolin already installed in ${PREFIX_DIR}."
fi

if [[ ! -d "${WS_DIR}/ORB_SLAM3" ]]; then
    echo "[3/6] Cloning UZ-SLAMLab/ORB_SLAM3..."
    git clone --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3.git
else
    echo "[3/6] ORB_SLAM3 already exists at ${WS_DIR}/ORB_SLAM3."
fi

cd "${WS_DIR}/ORB_SLAM3"
if [[ ! -f Vocabulary/ORBvoc.txt && -f Vocabulary/ORBvoc.txt.tar.gz ]]; then
    tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
fi

echo "[4/6] Patching ORB_SLAM3 CMake (C++17, -O3, Eigen 3.4) & applying VslamCihuyy hooks..."
# Revert any stale hooks first so cached Drive workspaces always pick up the latest DevBugFix hooks
python3 "${REPO_ROOT}/sw/orbslam3/kr260_deploy/apply_fpga_hooks.py" --revert \
    --orbslam3-dir "${WS_DIR}/ORB_SLAM3" \
    --vslam-dir "${REPO_ROOT}/sw/orbslam3"
find . -name 'CMakeLists.txt' -print0 | xargs -0 sed -i 's/-march=native/-O3/g'
find . -name 'CMakeLists.txt' -print0 | xargs -0 sed -i 's/-std=c++11/-std=c++17/g'
if [[ -f Thirdparty/Sophus/sophus/so2.cpp ]]; then
    sed -i 's/unit_complex_\.real() = 1\.;/unit_complex_.real(1.);/g' Thirdparty/Sophus/sophus/so2.cpp
    sed -i 's/unit_complex_\.imag() = 0\.;/unit_complex_.imag(0.);/g' Thirdparty/Sophus/sophus/so2.cpp
fi
if [[ -f include/LoopClosing.h ]]; then
    sed -i 's/\bbool mnFullBAIdx;/int mnFullBAIdx;/g' include/LoopClosing.h
fi

python3 "${REPO_ROOT}/sw/orbslam3/gen_cfg_header.py"
python3 "${REPO_ROOT}/sw/orbslam3/gen_pl_luts.py"
python3 "${REPO_ROOT}/sw/orbslam3/kr260_deploy/apply_fpga_hooks.py" \
    --orbslam3-dir "${WS_DIR}/ORB_SLAM3" \
    --vslam-dir "${REPO_ROOT}/sw/orbslam3"

echo "[5/6] Building DBoW2, g2o, libORB_SLAM3.so & mono_tum_kr260 (JOBS=${JOBS})..."
for tp in Thirdparty/DBoW2 Thirdparty/g2o; do
    if ls "$tp"/lib/lib*.so >/dev/null 2>&1; then
        echo "     $tp already built (skipping)."
    else
        cmake -S "$tp" -B "$tp/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-include cstdint -include limits"
        cmake --build "$tp/build" -j"${JOBS}"
    fi
done

cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="${PREFIX_DIR}" \
    -DCMAKE_BUILD_RPATH="${PREFIX_DIR}/lib" \
    -DOpenGL_GL_PREFERENCE=LEGACY \
    -DCMAKE_CXX_FLAGS="-include cstdint -include limits"
cmake --build build --target ORB_SLAM3 -j"${JOBS}"

OPENCV_FLAGS="$(pkg-config --cflags --libs opencv4 2>/dev/null || pkg-config --cflags --libs opencv)"
g++ -std=c++17 -O2 -Wall -Wextra \
    "${REPO_ROOT}/sw/orbslam3/mono_tum_kr260.cc" \
    -o "${WS_DIR}/ORB_SLAM3/Examples/Monocular/mono_tum_kr260" \
    -isystem "${WS_DIR}/ORB_SLAM3" \
    -isystem "${WS_DIR}/ORB_SLAM3/include" \
    -isystem "${WS_DIR}/ORB_SLAM3/include/CameraModels" \
    -isystem "${WS_DIR}/ORB_SLAM3/Thirdparty/Sophus" \
    -isystem "${PREFIX_DIR}/include" \
    -isystem /usr/include/eigen3 \
    ${OPENCV_FLAGS} \
    -L"${WS_DIR}/ORB_SLAM3/lib" \
    -L"${WS_DIR}/ORB_SLAM3/Thirdparty/DBoW2/lib" \
    -L"${WS_DIR}/ORB_SLAM3/Thirdparty/g2o/lib" \
    -L"${PREFIX_DIR}/lib" \
    -Wl,-rpath,"${WS_DIR}/ORB_SLAM3/lib:${WS_DIR}/ORB_SLAM3/Thirdparty/DBoW2/lib:${WS_DIR}/ORB_SLAM3/Thirdparty/g2o/lib:${PREFIX_DIR}/lib" \
    -lORB_SLAM3 -lDBoW2 -lg2o -lpangolin -lGL -lGLEW -lpthread -ldl -Wl,--allow-shlib-undefined

echo "[6/6] Building PL plugins (libvslam_cpu_pl.so & libvslam_cuda_pl.so)..."
make -C "${REPO_ROOT}/sw/orbslam3" cpu-plugin
if command -v nvcc >/dev/null 2>&1; then
    make -C "${REPO_ROOT}/sw/orbslam3" cuda-plugin
else
    echo "WARNING: nvcc not found; skipped libvslam_cuda_pl.so" >&2
fi

echo ""
echo "[OK] Stage 2 Colab build complete!"
echo "     Binary : ${WS_DIR}/ORB_SLAM3/Examples/Monocular/mono_tum_kr260"
echo "     CUDA PL: ${REPO_ROOT}/build/libvslam_cuda_pl.so"
