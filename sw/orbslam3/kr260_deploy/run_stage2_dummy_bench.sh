#!/usr/bin/env bash
# Stage 2 dummy.mp4 benchmark: ORB_SLAM3 mono_tum_kr260 CPU (VSLAM_USE_FPGA=0) vs FPGA (VSLAM_USE_FPGA=1).
# Requires mono_tum_kr260 already built (run_stage2_tum_bench.sh first).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"

ORBSLAM3_DIR="${ORBSLAM3_DIR:-$HOME/vslam_ws/ORB_SLAM3}"
WS_DIR="$(dirname "${ORBSLAM3_DIR}")"
LOCAL_PREFIX="${LOCAL_PREFIX:-${WS_DIR}/local}"
BITFILE="${BITFILE:-${REPO_ROOT}/local_assets/vslam.bit}"
VIDEO="${VIDEO:-${REPO_ROOT}/local_assets/dummy.mp4}"
TUM_DIR="${TUM_DIR:-${REPO_ROOT}/local_assets/dummy_tum}"
YAML_CFG="${YAML_CFG:-${REPO_ROOT}/sw/orbslam3/kr260_dummy.yaml}"
OUT_DIR="${OUT_DIR:-${REPO_ROOT}/sw/host/results/dummy_stage2}"
STRIDE="${STRIDE:-1}"
MAX_FRAMES="${MAX_FRAMES:-0}"
FORCE_CONVERT="${FORCE_CONVERT:-0}"
DO_LOAD_BIT="${DO_LOAD_BIT:-1}"
USE_VIEWER="${USE_VIEWER:-0}"

VOC_FILE="${ORBSLAM3_DIR}/Vocabulary/ORBvoc.txt"
MONO_BIN="${ORBSLAM3_DIR}/Examples/Monocular/mono_tum_kr260"

RUN_WRAP=()
MONO_ARGS=()
if [[ "${USE_VIEWER}" == "1" ]]; then
    MONO_ARGS+=(--viewer)
    if [[ -z "${DISPLAY:-}" ]] && command -v xvfb-run >/dev/null 2>&1; then
        RUN_WRAP=(xvfb-run -a)
    fi
fi

echo "[1/4] Checking inputs and converting video -> TUM sequence..."
if [[ ! -x "${MONO_BIN}" ]]; then
    echo "ERROR: mono_tum_kr260 not built at ${MONO_BIN}. Run run_stage2_tum_bench.sh first." >&2
    exit 1
fi
if [[ ! -f "${VIDEO}" ]]; then
    echo "ERROR: video not found at ${VIDEO}" >&2
    exit 1
fi
if [[ "${FORCE_CONVERT}" == "1" || ! -f "${TUM_DIR}/rgb.txt" ]]; then
    rm -rf "${TUM_DIR}"
    python3 "${SCRIPT_DIR}/mp4_to_tum.py" --video "${VIDEO}" --out-dir "${TUM_DIR}" \
        --stride "${STRIDE}" --max-frames "${MAX_FRAMES}"
else
    echo "      Reusing existing ${TUM_DIR} (FORCE_CONVERT=1 to rebuild)"
fi

export LD_LIBRARY_PATH="${LOCAL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
mkdir -p "${OUT_DIR}"

echo "[2/4] ORB_SLAM3 CPU-only (VSLAM_USE_FPGA=0)..."
(
    cd "${OUT_DIR}"
    rm -f KeyFrameTrajectory.txt CameraTrajectory.txt
    VSLAM_USE_FPGA=0 "${RUN_WRAP[@]}" "${MONO_BIN}" "${VOC_FILE}" "${YAML_CFG}" "${TUM_DIR}" "${MONO_ARGS[@]}" 2>&1 | tee orbslam3_cpu.log
    if [[ -f CameraTrajectory.txt ]]; then
        cp -f CameraTrajectory.txt orbslam3_cpu_traj.txt
    elif [[ -f KeyFrameTrajectory.txt ]]; then
        cp -f KeyFrameTrajectory.txt orbslam3_cpu_traj.txt
    fi
)

echo "[3/4] ORB_SLAM3 FPGA mode (VSLAM_USE_FPGA=1)..."
if [[ "${DO_LOAD_BIT}" == "1" ]]; then
    sudo bash -c "
      source /opt/xilinx/xrt/setup.sh 2>/dev/null || true
      source /etc/profile.d/pynq_venv.sh 2>/dev/null || true
      export XILINX_XRT=\"\${XILINX_XRT:-/usr}\"
      /usr/local/share/pynq-venv/bin/python3 \"${SCRIPT_DIR}/load_bitstream_pynq.py\" \"${BITFILE}\"
    "
fi
(
    cd "${OUT_DIR}"
    rm -f KeyFrameTrajectory.txt CameraTrajectory.txt
    FPGA_ENV=(VSLAM_USE_FPGA=1 VSLAM_FPGA_STATS=1 VSLAM_USE_DEVMEM=1 VSLAM_CMA_BACKEND=xrt)
    for var in VSLAM_TILE_GATE VSLAM_TILE_THR_LO VSLAM_TILE_MAX_LO VSLAM_TILE_MAX_HI \
               VSLAM_ADAPTIVE_THR VSLAM_ADAPTIVE_MIN_THR VSLAM_ADAPTIVE_MAX_THR; do
        if [[ -n "${!var+x}" ]]; then
            FPGA_ENV+=("${var}=${!var}")
        fi
    done
    sudo "${FPGA_ENV[@]}" \
        LD_LIBRARY_PATH="${LOCAL_PREFIX}/lib:${LD_LIBRARY_PATH:-}" \
        "${RUN_WRAP[@]}" "${MONO_BIN}" "${VOC_FILE}" "${YAML_CFG}" "${TUM_DIR}" "${MONO_ARGS[@]}" 2>&1 | tee orbslam3_fpga.log
    if [[ -f CameraTrajectory.txt ]]; then
        cp -f CameraTrajectory.txt orbslam3_fpga_traj.txt
    elif [[ -f KeyFrameTrajectory.txt ]]; then
        cp -f KeyFrameTrajectory.txt orbslam3_fpga_traj.txt
    fi
)

echo "[4/4] Summary..."
for m in cpu fpga; do
    echo "--- ${m} ---"
    grep -iE "mean tracking time|median tracking time" "${OUT_DIR}/orbslam3_${m}.log" || echo "(no timing lines found)"
done
if [[ -s "${OUT_DIR}/orbslam3_cpu_traj.txt" && -s "${OUT_DIR}/orbslam3_fpga_traj.txt" ]]; then
    python3 "${REPO_ROOT}/sw/host/src/compare_tum.py" \
        --gt "${OUT_DIR}/orbslam3_cpu_traj.txt" \
        --run "ORBSLAM3_FPGA:${OUT_DIR}/orbslam3_fpga_traj.txt" \
        --out-dir "${OUT_DIR}/stage2_compare" || true
fi
echo "STAGE2_DUMMY_BENCH: DONE"
