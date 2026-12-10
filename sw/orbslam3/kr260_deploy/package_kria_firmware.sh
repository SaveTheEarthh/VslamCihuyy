#!/usr/bin/env bash
# Package Kria KR260 xmutil firmware overlay under /lib/firmware/xilinx/vslam_cihuyy/
# Usage: sudo bash package_kria_firmware.sh <path/to/vslam_bd_wrapper.bit> <path/to/vslam_cihuyy.dtbo>
set -euo pipefail

if [[ $# -lt 2 ]]; then
    echo "Usage: sudo $0 <vslam_bd_wrapper.bit> <vslam_cihuyy.dtbo>" >&2
    exit 2
fi

BIT_IN="$(realpath "$1")"
DTBO_IN="$(realpath "$2")"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_NAME="vslam_cihuyy"
FW_DIR="/lib/firmware/xilinx/${APP_NAME}"
WORK_DIR="$(mktemp -d)"
trap 'rm -rf "$WORK_DIR"' EXIT

if [[ ! -f "$BIT_IN" ]]; then
    echo "Missing bitfile: $BIT_IN" >&2
    exit 1
fi
if [[ ! -f "$DTBO_IN" ]]; then
    echo "Missing dtbo: $DTBO_IN" >&2
    exit 1
fi

BIT_BIN_OUT="${WORK_DIR}/${APP_NAME}.bit.bin"

if command -v bootgen >/dev/null 2>&1; then
    echo "[INFO] Converting .bit -> .bit.bin via bootgen..."
    cp "$BIT_IN" "${WORK_DIR}/vslam_bd_wrapper.bit"
    cp "${HERE}/vslam.bif" "${WORK_DIR}/vslam.bif"
    (cd "$WORK_DIR" && bootgen -image vslam.bif -arch zynqmp -process_bitstream bin -w on)
    mv "${WORK_DIR}/vslam_bd_wrapper.bit.bin" "$BIT_BIN_OUT"
else
    echo "[INFO] bootgen not found; stripping Xilinx .bit header + 32-bit byte-swapping via python3..."
    python3 - "$BIT_IN" "$BIT_BIN_OUT" << 'PY'
import struct, sys

raw = open(sys.argv[1], "rb").read()
# Find Xilinx sync word 0xAA995566 (big-endian inside .bit) and align to bitstream payload
sync = b"\xaa\x99\x55\x66"
idx = raw.find(sync)
if idx < 0:
    raise SystemExit("ERROR: Xilinx sync word 0xAA995566 not found in .bit file")
# Xilinx .bit files prepend 0xFFFFFFFF dummy words right before 0xAA995566; start at 0xFFFFFFFF block if present
start = idx
while start >= 4 and raw[start - 4 : start] == b"\xff\xff\xff\xff":
    start -= 4
payload = raw[start:]
if len(payload) % 4 != 0:
    raise SystemExit(f"ERROR: bitstream payload length {len(payload)} not 4-byte aligned")

# PCAP / FPGA manager expects 32-bit word byte-swapped .bit.bin
swapped = bytearray(len(payload))
for off in range(0, len(payload), 4):
    w = struct.unpack_from(">I", payload, off)[0]
    struct.pack_into("<I", swapped, off, w)

open(sys.argv[2], "wb").write(swapped)
print(f"Wrote {len(swapped)} bytes to {sys.argv[2]} (payload offset={start})")
PY
fi

sudo mkdir -p "$FW_DIR"
sudo cp "$BIT_BIN_OUT" "${FW_DIR}/${APP_NAME}.bit.bin"
sudo cp "$DTBO_IN"     "${FW_DIR}/${APP_NAME}.dtbo"
sudo cp "${HERE}/shell.json" "${FW_DIR}/shell.json"

echo "[OK] Installed firmware to ${FW_DIR}:"
ls -lh "$FW_DIR"
echo ""
echo "Next on KR260:"
echo "  sudo xmutil unloadapp"
echo "  sudo xmutil loadapp ${APP_NAME}"
echo "  ls -l /dev/uio*"
