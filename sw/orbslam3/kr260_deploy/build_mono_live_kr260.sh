#!/usr/bin/env bash
# Compile sw/orbslam3/mono_live_kr260.cc against existing ORB_SLAM3 build on Kria KR260 (~5s).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
ORBSLAM3_DIR="${ORBSLAM3_DIR:-$HOME/vslam_ws/ORB_SLAM3}"
LOCAL_PREFIX="${LOCAL_PREFIX:-$(dirname "${ORBSLAM3_DIR}")/local}"
SRC="${REPO_ROOT}/sw/orbslam3/mono_live_kr260.cc"
OUT="${ORBSLAM3_DIR}/Examples/Monocular/mono_live_kr260"

if [[ ! -f "${ORBSLAM3_DIR}/lib/libORB_SLAM3.so" ]]; then
    echo "ERROR: ${ORBSLAM3_DIR}/lib/libORB_SLAM3.so not found. Build ORB_SLAM3 first." >&2
    exit 1
fi

OPENCV_FLAGS="$(pkg-config --cflags --libs opencv4 2>/dev/null || pkg-config --cflags --libs opencv)"
OPT_FLAGS="-O3"
if [[ "$(uname -m)" == "aarch64" ]]; then
    OPT_FLAGS="-O3 -mcpu=cortex-a53"
fi

g++ -std=c++14 ${OPT_FLAGS} -Wall -Wextra \
    "${SRC}" -o "${OUT}" \
    -isystem "${ORBSLAM3_DIR}" \
    -isystem "${ORBSLAM3_DIR}/include" \
    -isystem "${ORBSLAM3_DIR}/include/CameraModels" \
    -isystem "${ORBSLAM3_DIR}/Thirdparty/Sophus" \
    -isystem "${LOCAL_PREFIX}/include" \
    -isystem /usr/include/eigen3 \
    ${OPENCV_FLAGS} \
    -L"${ORBSLAM3_DIR}/lib" \
    -L"${ORBSLAM3_DIR}/Thirdparty/DBoW2/lib" \
    -L"${ORBSLAM3_DIR}/Thirdparty/g2o/lib" \
    -L"${LOCAL_PREFIX}/lib" \
    -Wl,-rpath,"${ORBSLAM3_DIR}/lib:${ORBSLAM3_DIR}/Thirdparty/DBoW2/lib:${ORBSLAM3_DIR}/Thirdparty/g2o/lib:${LOCAL_PREFIX}/lib" \
    -lORB_SLAM3 -lDBoW2 -lg2o -lpangolin -lOpenGL -lGL -lGLEW -lpthread

echo "[OK] Built ${OUT}"
