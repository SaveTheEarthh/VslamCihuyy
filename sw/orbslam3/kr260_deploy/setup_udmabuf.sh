#!/usr/bin/env bash
# Load/verify u-dma-buf on Kria KR260 Ubuntu and validate <2 GB physical address
# when using 32-bit AXI DMA addressing (`addr_32bit_only=true`).
set -euo pipefail

BUF_NAME="${1:-udmabuf0}"
BUF_SIZE="${2:-4194304}"  # 4 MB (>= pixel + BufA 328KB + BufB 723KB + MatchOut 33KB)

if [[ ! -d "/sys/class/u-dma-buf/${BUF_NAME}" ]]; then
    echo "[INFO] Loading u-dma-buf module (${BUF_NAME}=${BUF_SIZE} bytes)..."
    sudo modprobe u-dma-buf "${BUF_NAME}=${BUF_SIZE}"
fi

if [[ ! -e "/dev/${BUF_NAME}" ]]; then
    echo "[ERROR] /dev/${BUF_NAME} did not appear after modprobe u-dma-buf." >&2
    exit 1
fi

sudo chmod 0666 "/dev/${BUF_NAME}"
PHYS_HEX="$(cat "/sys/class/u-dma-buf/${BUF_NAME}/phys_addr")"
SIZE_DEC="$(cat "/sys/class/u-dma-buf/${BUF_NAME}/size")"

echo "[INFO] /dev/${BUF_NAME}: phys_addr=${PHYS_HEX}, size=${SIZE_DEC} B"

python3 - "$PHYS_HEX" "$SIZE_DEC" << 'PY'
import sys
phys = int(sys.argv[1], 0)
sz = int(sys.argv[2], 0)
limit = 0x8000_0000
if phys + sz > limit:
    print(f"[WARN] Buffer [0x{phys:x}, 0x{phys+sz:x}) crosses 2 GB (0x80000000)!")
    print("       If vslam_bd.bd uses 32-bit DMA, either enable 40-bit DMA in Vivado")
    print("       or pass --allow-64bit / VSLAM_DMA_32BIT=0 only if HP*_DDR_HIGH is mapped.")
    sys.exit(2)
print("[OK] Physical address fits within 32-bit DDR_LOW (< 2 GB).")
PY
