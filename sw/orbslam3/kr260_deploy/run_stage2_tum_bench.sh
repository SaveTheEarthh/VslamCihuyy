#!/usr/bin/env bash
# End-to-end Stage 2 TUM RGB-D benchmark on KR260:
#   1. Ensures vslam.bit is programmed on PL
#   2. Applies reversible KR260 FPGA hooks into ORB_SLAM3 (and builds if requested)
#   3. Runs ORB_SLAM3 mono_tum_kr260 in CPU mode (VSLAM_USE_FPGA=0)
#   4. Runs ORB_SLAM3 mono_tum_kr260 in FPGA mode (VSLAM_USE_FPGA=1)
#   5. Compares Stage 1 PYNQ + ORB_SLAM3 CPU + ORB_SLAM3 FPGA via compare_tum.py
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"

ORBSLAM3_DIR="${ORBSLAM3_DIR:-$HOME/vslam_ws/ORB_SLAM3}"
WS_DIR="$(dirname "${ORBSLAM3_DIR}")"
LOCAL_PREFIX="${LOCAL_PREFIX:-${WS_DIR}/local}"
BITFILE="${BITFILE:-${REPO_ROOT}/local_assets/vslam.bit}"
TUM_DIR="${TUM_DIR:-${REPO_ROOT}/local_assets/rgbd_dataset_freiburg1_xyz}"
YAML_CFG="${YAML_CFG:-${REPO_ROOT}/sw/orbslam3/kr260_tum_fr1.yaml}"
OUT_DIR="${OUT_DIR:-${REPO_ROOT}/sw/host/results/tum_fr1_xyz}"
JOBS="${JOBS:-1}"
DO_BUILD="${DO_BUILD:-1}"

if [[ ! -d "${TUM_DIR}" ]]; then
    echo "ERROR: TUM dataset directory not found at ${TUM_DIR}" >&2
    exit 1
fi

VOC_FILE="${ORBSLAM3_DIR}/Vocabulary/ORBvoc.txt"
MONO_BIN="${ORBSLAM3_DIR}/Examples/Monocular/mono_tum_kr260"

RUN_WRAP=()
if [[ -z "${DISPLAY:-}" ]] && command -v xvfb-run >/dev/null 2>&1; then
    RUN_WRAP=(xvfb-run -a)
fi

if [[ "${DO_BUILD}" == "1" ]]; then
    echo "[1/5] Applying reversible KR260 FPGA hooks to ${ORBSLAM3_DIR}..."
    python3 "${SCRIPT_DIR}/apply_fpga_hooks.py" --revert --orbslam3-dir "${ORBSLAM3_DIR}" --vslam-dir "${REPO_ROOT}/sw/orbslam3"
    python3 "${SCRIPT_DIR}/apply_fpga_hooks.py" --orbslam3-dir "${ORBSLAM3_DIR}" --vslam-dir "${REPO_ROOT}/sw/orbslam3"

    echo "[2/5] Building ORB_SLAM3 + mono_tum_kr260 (JOBS=${JOBS})..."
    cmake -S "${ORBSLAM3_DIR}" -B "${ORBSLAM3_DIR}/build" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH="${LOCAL_PREFIX}" \
        -DCMAKE_BUILD_RPATH="${LOCAL_PREFIX}/lib"
    cmake --build "${ORBSLAM3_DIR}/build" --target ORB_SLAM3 -j"${JOBS}"
    ORBSLAM3_DIR="${ORBSLAM3_DIR}" LOCAL_PREFIX="${LOCAL_PREFIX}" bash "${SCRIPT_DIR}/build_mono_tum_kr260.sh"
else
    echo "[1/5]-[2/5] DO_BUILD=0: using existing mono_tum_kr260 at ${MONO_BIN}"
fi

if [[ ! -x "${MONO_BIN}" ]]; then
    echo "ERROR: mono_tum_kr260 binary not found at ${MONO_BIN}" >&2
    exit 1
fi

export LD_LIBRARY_PATH="${LOCAL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
mkdir -p "${OUT_DIR}"

echo "[3/5] Running ORB_SLAM3 CPU-only baseline (VSLAM_USE_FPGA=0)..."
(
    cd "${OUT_DIR}"
    rm -f KeyFrameTrajectory.txt CameraTrajectory.txt
    VSLAM_USE_FPGA=0 "${RUN_WRAP[@]}" "${MONO_BIN}" "${VOC_FILE}" "${YAML_CFG}" "${TUM_DIR}"
    if [[ -s CameraTrajectory.txt ]]; then
        cp -f CameraTrajectory.txt "${OUT_DIR}/orbslam3_cpu_traj.txt"
    elif [[ -s KeyFrameTrajectory.txt ]]; then
        cp -f KeyFrameTrajectory.txt "${OUT_DIR}/orbslam3_cpu_traj.txt"
    fi
)

echo "[4/5] Programming bitstream & running ORB_SLAM3 FPGA mode (VSLAM_USE_FPGA=1)..."
sudo bash -c "
  source /opt/xilinx/xrt/setup.sh 2>/dev/null || true
  source /etc/profile.d/pynq_venv.sh 2>/dev/null || true
  export XILINX_XRT=\"\${XILINX_XRT:-/usr}\"
  /usr/local/share/pynq-venv/bin/python3 \"${SCRIPT_DIR}/load_bitstream_pynq.py\" \"${BITFILE}\"
"

(
    cd "${OUT_DIR}"
    rm -f KeyFrameTrajectory.txt CameraTrajectory.txt
    FPGA_ENV=(VSLAM_USE_FPGA=1 VSLAM_FPGA_STATS=1 VSLAM_USE_DEVMEM=1 VSLAM_CMA_BACKEND=xrt)
    for var in VSLAM_TILE_GATE VSLAM_TILE_THR_LO VSLAM_TILE_MAX_LO VSLAM_TILE_MAX_HI \
               VSLAM_HARRIS_RESCORE \
               VSLAM_ADAPTIVE_THR VSLAM_ADAPTIVE_MIN_THR VSLAM_ADAPTIVE_MAX_THR; do
        if [[ -n "${!var+x}" ]]; then
            FPGA_ENV+=("${var}=${!var}")
        fi
    done
    sudo "${FPGA_ENV[@]}" \
        LD_LIBRARY_PATH="${LOCAL_PREFIX}/lib:${LD_LIBRARY_PATH:-}" \
        "${RUN_WRAP[@]}" "${MONO_BIN}" "${VOC_FILE}" "${YAML_CFG}" "${TUM_DIR}"
    if [[ -s CameraTrajectory.txt ]]; then
        cp -f CameraTrajectory.txt "${OUT_DIR}/orbslam3_fpga_traj.txt"
    elif [[ -s KeyFrameTrajectory.txt ]]; then
        cp -f KeyFrameTrajectory.txt "${OUT_DIR}/orbslam3_fpga_traj.txt"
    fi
)

echo "[5/5] Comparing trajectories vs groundtruth.txt..."
CMP_ARGS=(--gt "${TUM_DIR}/groundtruth.txt")
if [[ -f "${OUT_DIR}/tum_fr1_xyz_traj.txt" && -f "${OUT_DIR}/tum_fr1_xyz_run.json" ]]; then
    CMP_ARGS+=(--run "KR260_PYNQ:${OUT_DIR}/tum_fr1_xyz_traj.txt:${OUT_DIR}/tum_fr1_xyz_run.json")
fi
if [[ -f "${OUT_DIR}/orbslam3_cpu_traj.txt" ]]; then
    CMP_ARGS+=(--run "ORBSLAM3_CPU:${OUT_DIR}/orbslam3_cpu_traj.txt")
fi
if [[ -f "${OUT_DIR}/orbslam3_fpga_traj.txt" ]]; then
    CMP_ARGS+=(--run "ORBSLAM3_FPGA:${OUT_DIR}/orbslam3_fpga_traj.txt")
fi
CMP_ARGS+=(--out-dir "${OUT_DIR}/stage2_compare")

python3 "${REPO_ROOT}/sw/host/src/compare_tum.py" "${CMP_ARGS[@]}"
echo "STAGE2_TUM_BENCH: DONE"
