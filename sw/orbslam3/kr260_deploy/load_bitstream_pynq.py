#!/usr/bin/env python3
"""Load a Vivado .bit (+ matching .hwh) onto Kria KR260 PL via PYNQ and exit.

Once loaded, the PL logic and 200 MHz `pl_clk0` remain active so Track-2 C++
binaries (`kr260_hw_smoke --devmem`, `FpgaVslamDriver`) can drive `0xA000_0000..`
directly via `/dev/mem` + `u-dma-buf` without needing a `.dtbo` overlay.

Run on KR260 (with XRT & PYNQ env sourced):
    sudo bash -c 'source /opt/xilinx/xrt/setup.sh 2>/dev/null || true; \
      source /etc/profile.d/pynq_venv.sh 2>/dev/null || true; \
      export XILINX_XRT=${XILINX_XRT:-/usr}; \
      /usr/local/share/pynq-venv/bin/python3 sw/orbslam3/kr260_deploy/load_bitstream_pynq.py local_assets/vslam.bit'
"""

from __future__ import annotations

import argparse
import os
import sys


def main() -> int:
    ap = argparse.ArgumentParser(description="Program KR260 PL via PYNQ Overlay and print IP map")
    ap.add_argument("bitfile", help="Path to vslam.bit (matching .hwh must sit beside it)")
    args = ap.parse_args()

    bit_path = os.path.abspath(args.bitfile)
    if not os.path.isfile(bit_path):
        print(f"ERROR: Bitstream not found: {bit_path}", file=sys.stderr)
        return 1

    from pynq import Overlay  # type: ignore

    ov = Overlay(bit_path, download=True)
    print(f"[OK] Loaded bitstream: {bit_path}")
    for name, info in sorted(ov.ip_dict.items()):
        if not isinstance(info, dict):
            continue
        phys = info.get("phys_addr")
        rng = info.get("addr_range")
        if phys is None or rng is None:
            print(f"  {name:24s} (no AXI-Lite address range)")
            continue
        print(f"  {name:24s} phys=0x{phys:08x} range=0x{rng:x}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
