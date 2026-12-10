#!/usr/bin/env python3
"""Layer-1 PS hardware driver abstraction for VslamCihuyy PL (Kria KR260 / K26 SOM).

Provides one uniform interface (`VslamFpgaDriver`) backed by three transports:
  1. `PynqVslamDriver`: Kria-PYNQ on KR260 Ubuntu (`Overlay`, `MMIO`, uncached CMA).
  2. `UioVslamDriver` : Linux `/dev/uio*` + `/dev/udmabuf*` pure-Python `mmap` (no PYNQ).
  3. `MockVslamDriver`: Bit-exact local software emulation (runs on any Linux/Windows PC
                        using the repo's golden models + genuine Buffer-A/B byte packing).

All AXI4-Lite addresses & register layouts are derived verbatim from:
  - `impl/VSLAM/VSLAM.srcs/sources_1/bd/vslam_bd/vslam_bd.bd`
  - `hw/frontend_top/rtl/vslam_pl_top.sv`
  - `hw/frontend_top/rtl/orb_extractor_ip.sv`
  - `hw/matcher/rtl/orb_match_top.sv`
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import mmap
import os
import struct
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

_SRC_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.normpath(os.path.join(_SRC_DIR, "../../.."))
for _p in (
    _SRC_DIR,
    os.path.join(_ROOT, "common/model"),
    os.path.join(_ROOT, "hw/pyramid/model"),
    os.path.join(_ROOT, "hw/frontend_top/model"),
    os.path.join(_ROOT, "hw/orientation/model"),
    os.path.join(_ROOT, "hw/rbrief/model"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vslam_cfg import CFG
from orb_records import (
    FramePacket,
    HEADER_SIZE,
    MAX_RECORDS,
    RECORD_SIZE,
    angle_u16_from_quad_sec,
    parse_frame_bytes,
    serialize_frame_bytes,
    unpack_matcher_output,
)

# ---------------------------------------------------------------------------
# Hardware Address Map (verified against vslam_bd.bd)
# ---------------------------------------------------------------------------
AXI_DMA_0_BASE = 0xA000_0000  # Extractor DMA: MM2S 32b pixels, S2MM 64b Buffer A
AXI_DMA_1_BASE = 0xA001_0000  # Matcher DMA  : MM2S 64b Buffer B, S2MM 32b matches
VSLAM_PL_BASE  = 0xA002_0000  # vslam_pl_top_bd_0 (4 KB)

# Extractor AXI4-Lite registers (orb_extractor_ip.sv, offset +0x000)
EXT_REG_CTRL     = 0x000  # W[0]=start, W[1]=abort; R={tlast_err,arb_ovf,kp_ovf,done,busy}
EXT_REG_THR      = 0x004  # R/W: {24'd0, thr[7:0]}
EXT_REG_FRAME_ID = 0x008  # R/W: frame_id[31:0]
EXT_REG_TS_LO    = 0x00C  # R/W: timestamp_ns[31:0]
EXT_REG_TS_HI    = 0x010  # R/W: timestamp_ns[63:32]
EXT_REG_STATUS   = 0x014  # R  : {n_dropped[15:0], input_fifo_level[15:0]}
EXT_REG_N_PIXELS = 0x018  # R  : pixels consumed
EXT_REG_IMG_DIM  = 0x01C  # R  : {IMG_H[15:0], IMG_W[15:0]}
EXT_REG_ERR_STAT = 0x020  # R  : {23'd0, tlast_err[8], arb_ovf_mask[7:4], kp_ovf_mask[3:0]}

EXT_CTRL_START     = 1 << 0
EXT_CTRL_ABORT     = 1 << 1
EXT_STAT_BUSY      = 1 << 0
EXT_STAT_DONE      = 1 << 1
EXT_STAT_KP_OVF    = 1 << 2
EXT_STAT_ARB_OVF   = 1 << 3
EXT_STAT_TLAST_ERR = 1 << 4

# Matcher AXI4-Lite registers (orb_match_top.sv, offset +0x100 via vslam_pl_top.sv)
MAT_REG_CTRL      = 0x100  # W[0]=start, W[1]=abort; R={cfg_clamp,done,busy}
MAT_REG_N_TRAIN   = 0x104  # R/W: 0..8192
MAT_REG_N_QUERY   = 0x108  # R/W: 0..8192
MAT_REG_TH_DIST   = 0x10C  # R/W: Hamming threshold (ORB-SLAM3 init: 50)
MAT_REG_FLAGS     = 0x110  # R/W: bit0=one_to_one, bit1=check_orient
MAT_REG_N_MATCHES = 0x114  # R  : number of matches of last run

MAT_CTRL_START     = 1 << 0
MAT_CTRL_ABORT     = 1 << 1
MAT_STAT_BUSY      = 1 << 0
MAT_STAT_DONE      = 1 << 1
MAT_STAT_CFG_CLAMP = 1 << 2
MAT_FLAG_ONE2ONE   = 1 << 0
MAT_FLAG_ORIENT    = 1 << 1

# Xilinx AXI DMA v7.1 Simple Mode Register Offsets (PG021)
DMA_MM2S_DMACR  = 0x00
DMA_MM2S_DMASR  = 0x04
DMA_MM2S_SA     = 0x18
DMA_MM2S_SA_MSB = 0x1C
DMA_MM2S_LENGTH = 0x28

DMA_S2MM_DMACR  = 0x30
DMA_S2MM_DMASR  = 0x34
DMA_S2MM_DA     = 0x48
DMA_S2MM_DA_MSB = 0x4C
DMA_S2MM_LENGTH = 0x58

DMA_CR_RUNSTOP  = 1 << 0
DMA_CR_RESET    = 1 << 2
DMA_SR_HALTED   = 1 << 0
DMA_SR_IDLE     = 1 << 1
DMA_SR_ERR_MASK = (1 << 4) | (1 << 5) | (1 << 6)  # DMAIntErr | DMASlvErr | DMADecErr
DMA_SR_IOC_IRQ  = 1 << 12
DMA_SR_ERR_IRQ  = 1 << 14

# Worst-case Buffer-A / Buffer-B byte sizes
MAX_BUF_A_BYTES     = HEADER_SIZE + MAX_RECORDS * RECORD_SIZE  # 64 + 8192*40 = 327,744 B
MAX_BUF_B_WORDS     = int(CFG.MATCH_LIM_LEN) + 5 * int(CFG.MATCH_MAX_TRAIN) + 6 * int(CFG.MATCH_MAX_QUERY)
MAX_BUF_B_BYTES     = MAX_BUF_B_WORDS * 8                      # 722,952 B
MAX_MATCH_OUT_BYTES = int(CFG.MATCH_MAX_QUERY) * 4             # 32,768 B
DDR_LOW_32B_LIMIT   = 0x8000_0000                              # 2 GB boundary for 32-bit DMA


@dataclass
class ExtractStats:
    elapsed_ms: float
    rx_bytes: int
    n_records: int
    n_dropped: int
    n_pixels: int
    kp_ovf_mask: int
    arb_ovf_mask: int
    tlast_err: bool


@dataclass
class MatchStats:
    elapsed_ms: float
    n_train: int
    n_query: int
    n_matches: int
    cfg_clamp: bool


class VslamHardwareError(RuntimeError):
    """Raised on AXI-DMA error, timeout, or PL protocol mismatch."""


# ---------------------------------------------------------------------------
# Abstract Transport Interface (Layer 1)
# ---------------------------------------------------------------------------
class VslamFpgaDriver(ABC):
    """Uniform PS->PL hardware driver contract (implemented by PYNQ, UIO, and Mock)."""

    def __enter__(self) -> "VslamFpgaDriver":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    @abstractmethod
    def probe(self) -> Dict[str, Any]:
        """Verify PL register reachability and return `{width, height, ext_ctrl, mat_ctrl}`."""

    @abstractmethod
    def extract_frame(
        self,
        img_u8: np.ndarray,
        frame_id: int = 0,
        timestamp_ns: int = 0,
        thr: int = int(CFG.FAST_THR),
        timeout_s: float = 2.0,
        include_desc_hex: bool = True,
        cull_max_features: int = 0,
    ) -> Tuple[FramePacket, ExtractStats]:
        """Run one grayscale frame through DMA0 + `orb_extractor_ip` and return parsed Buffer A."""

    @abstractmethod
    def match_job(
        self,
        job: Dict[str, Any],
        timeout_s: float = 2.0,
        unmap_train_indices: bool = True,
    ) -> Tuple[List[Tuple[int, int]], MatchStats]:
        """Run a `pack_matcher_job_stream()` job through DMA1 + `orb_match_top`.

        Returns list of `(train_idx_or_neg1, hamming_dist)` per query. When
        `unmap_train_indices=True` and `job` contains `sorted_train_indices`, indices are
        mapped back from sorted Buffer-B order to the caller's original train keypoint order.
        """

    @abstractmethod
    def abort_all(self) -> None:
        """Issue safe AXI4-Stream SW abort (`CTRL[1]`) on extractor & matcher and reset DMAs."""

    @abstractmethod
    def close(self) -> None:
        """Release MMIO mappings and contiguous DMA buffers."""


# ---------------------------------------------------------------------------
# Shared Low-Level Register/DMA Engine (used by both PYNQ and UIO drivers)
# ---------------------------------------------------------------------------
class _SimpleAxiDma:
    """Thin register-level wrapper around Xilinx AXI DMA v7.1 in Simple Mode (c_include_sg=0)."""

    def __init__(self, mmio: Any, name: str, addr_32bit_only: bool = True) -> None:
        self.mmio = mmio
        self.name = name
        self.addr_32bit_only = addr_32bit_only

    def _check_phys(self, phys_addr: int, nbytes: int) -> None:
        if phys_addr < 0 or nbytes <= 0:
            raise ValueError(f"{self.name}: invalid DMA addr=0x{phys_addr:x} nbytes={nbytes}")
        if self.addr_32bit_only and (phys_addr + nbytes) > DDR_LOW_32B_LIMIT:
            raise VslamHardwareError(
                f"{self.name}: physical buffer 0x{phys_addr:x}+0x{nbytes:x} exceeds 2 GB "
                f"32-bit DDR_LOW limit (enable 40-bit DMA in vslam_bd.bd or allocate GFP_DMA32)."
            )

    def reset(self, timeout_s: float = 0.5) -> None:
        self.mmio.write(DMA_MM2S_DMACR, DMA_CR_RESET)
        self.mmio.write(DMA_S2MM_DMACR, DMA_CR_RESET)
        t0 = time.monotonic()
        while (self.mmio.read(DMA_MM2S_DMACR) & DMA_CR_RESET) or (self.mmio.read(DMA_S2MM_DMACR) & DMA_CR_RESET):
            if time.monotonic() - t0 > timeout_s:
                raise VslamHardwareError(f"{self.name}: DMA reset timed out")
        # Clear sticky IRQ/status bits and assert Run/Stop
        self.mmio.write(DMA_MM2S_DMASR, DMA_SR_IOC_IRQ | DMA_SR_ERR_IRQ)
        self.mmio.write(DMA_S2MM_DMASR, DMA_SR_IOC_IRQ | DMA_SR_ERR_IRQ)
        self.mmio.write(DMA_MM2S_DMACR, DMA_CR_RUNSTOP)
        self.mmio.write(DMA_S2MM_DMACR, DMA_CR_RUNSTOP)

    def arm_s2mm(self, phys_addr: int, max_bytes: int) -> None:
        self._check_phys(phys_addr, max_bytes)
        self.mmio.write(DMA_S2MM_DMASR, DMA_SR_IOC_IRQ | DMA_SR_ERR_IRQ)
        self.mmio.write(DMA_S2MM_DMACR, DMA_CR_RUNSTOP)
        self.mmio.write(DMA_S2MM_DA, phys_addr & 0xFFFFFFFF)
        self.mmio.write(DMA_S2MM_DA_MSB, (phys_addr >> 32) & 0xFFFFFFFF)
        self.mmio.write(DMA_S2MM_LENGTH, int(max_bytes))

    def start_mm2s(self, phys_addr: int, nbytes: int) -> None:
        self._check_phys(phys_addr, nbytes)
        self.mmio.write(DMA_MM2S_DMASR, DMA_SR_IOC_IRQ | DMA_SR_ERR_IRQ)
        self.mmio.write(DMA_MM2S_DMACR, DMA_CR_RUNSTOP)
        self.mmio.write(DMA_MM2S_SA, phys_addr & 0xFFFFFFFF)
        self.mmio.write(DMA_MM2S_SA_MSB, (phys_addr >> 32) & 0xFFFFFFFF)
        self.mmio.write(DMA_MM2S_LENGTH, int(nbytes))

    def wait_mm2s(self, timeout_s: float) -> None:
        t0 = time.monotonic()
        while True:
            sr = int(self.mmio.read(DMA_MM2S_DMASR))
            if sr & DMA_SR_ERR_MASK:
                raise VslamHardwareError(f"{self.name} MM2S error: DMASR=0x{sr:08x}")
            if (sr & DMA_SR_IDLE) or (sr & DMA_SR_IOC_IRQ):
                return
            if time.monotonic() - t0 > timeout_s:
                raise VslamHardwareError(f"{self.name} MM2S timeout: DMASR=0x{sr:08x}")

    def wait_s2mm(self, timeout_s: float) -> int:
        t0 = time.monotonic()
        while True:
            sr = int(self.mmio.read(DMA_S2MM_DMASR))
            if sr & DMA_SR_ERR_MASK:
                raise VslamHardwareError(f"{self.name} S2MM error: DMASR=0x{sr:08x}")
            if (sr & DMA_SR_IDLE) or (sr & DMA_SR_IOC_IRQ):
                return int(self.mmio.read(DMA_S2MM_LENGTH))
            if time.monotonic() - t0 > timeout_s:
                raise VslamHardwareError(f"{self.name} S2MM timeout: DMASR=0x{sr:08x}")


class _RegisterVslamDriverBase(VslamFpgaDriver):
    """Implements the exact PL+DMA protocol over abstract MMIO + CMA buffer views."""

    def __init__(
        self,
        pl_mmio: Any,
        dma0_mmio: Any,
        dma1_mmio: Any,
        buf_pix: Tuple[np.ndarray, int],
        buf_a: Tuple[np.ndarray, int],
        buf_b: Tuple[np.ndarray, int],
        buf_match: Tuple[np.ndarray, int],
        addr_32bit_only: bool = True,
        flush_fn: Optional[Callable[[np.ndarray], None]] = None,
        invalidate_fn: Optional[Callable[[np.ndarray], None]] = None,
    ) -> None:
        self._pl = pl_mmio
        self._dma0 = _SimpleAxiDma(dma0_mmio, "axi_dma_0", addr_32bit_only=addr_32bit_only)
        self._dma1 = _SimpleAxiDma(dma1_mmio, "axi_dma_1", addr_32bit_only=addr_32bit_only)
        self._buf_pix, self._phys_pix = buf_pix
        self._buf_a, self._phys_a = buf_a
        self._buf_b, self._phys_b = buf_b
        self._buf_match, self._phys_match = buf_match
        self._flush = flush_fn or (lambda _arr: None)
        self._invalidate = invalidate_fn or (lambda _arr: None)

        self._dma0.reset()
        self._dma1.reset()
        info = self.probe()
        self.img_w = int(info["width"])
        self.img_h = int(info["height"])

    def probe(self) -> Dict[str, Any]:
        dim = int(self._pl.read(EXT_REG_IMG_DIM))
        w = dim & 0xFFFF
        h = (dim >> 16) & 0xFFFF
        ext_ctrl = int(self._pl.read(EXT_REG_CTRL))
        mat_ctrl = int(self._pl.read(MAT_REG_CTRL))
        if w == 0 or h == 0:
            raise VslamHardwareError(f"PL IMG_DIM read invalid (0x{dim:08x}); is bitstream loaded?")
        return {
            "width": w,
            "height": h,
            "ext_ctrl": ext_ctrl,
            "mat_ctrl": mat_ctrl,
        }

    def extract_frame(
        self,
        img_u8: np.ndarray,
        frame_id: int = 0,
        timestamp_ns: int = 0,
        thr: int = int(CFG.FAST_THR),
        timeout_s: float = 2.0,
        include_desc_hex: bool = True,
        cull_max_features: int = 0,
    ) -> Tuple[FramePacket, ExtractStats]:
        arr = np.ascontiguousarray(img_u8, dtype=np.uint8)
        if arr.ndim != 2 or arr.shape != (self.img_h, self.img_w):
            raise ValueError(
                f"extract_frame expected shape ({self.img_h}, {self.img_w}) matching PL IMG_DIM, "
                f"got {arr.shape}"
            )
        nbytes = arr.nbytes
        if nbytes > self._buf_pix.nbytes:
            raise ValueError(f"Pixel buffer too small: need {nbytes} B, have {self._buf_pix.nbytes} B")

        t_start = time.perf_counter()
        self._buf_pix[:nbytes] = arr.ravel()
        self._flush(self._buf_pix)

        # 1. Program Extractor metadata & threshold
        self._pl.write(EXT_REG_THR, int(thr) & 0xFF)
        self._pl.write(EXT_REG_FRAME_ID, int(frame_id) & 0xFFFFFFFF)
        self._pl.write(EXT_REG_TS_LO, int(timestamp_ns) & 0xFFFFFFFF)
        self._pl.write(EXT_REG_TS_HI, (int(timestamp_ns) >> 32) & 0xFFFFFFFF)

        # 2. Arm S2MM BEFORE starting extractor & MM2S to prevent AXIS back-pressure deadlock
        self._dma0.arm_s2mm(self._phys_a, min(MAX_BUF_A_BYTES, self._buf_a.nbytes))

        # 3. Pulse Extractor CTRL.start, then launch MM2S pixel burst
        self._pl.write(EXT_REG_CTRL, EXT_CTRL_START)
        self._dma0.start_mm2s(self._phys_pix, nbytes)

        try:
            self._dma0.wait_mm2s(timeout_s)
            rx_bytes = self._dma0.wait_s2mm(timeout_s)
            t0 = time.monotonic()
            while True:
                ctrl = int(self._pl.read(EXT_REG_CTRL))
                if (ctrl & EXT_STAT_DONE) and not (ctrl & EXT_STAT_BUSY):
                    break
                if time.monotonic() - t0 > timeout_s:
                    raise VslamHardwareError(f"Extractor done timeout: CTRL=0x{ctrl:08x}")
        except Exception:
            self.abort_all()
            raise

        status = int(self._pl.read(EXT_REG_STATUS))
        n_pixels = int(self._pl.read(EXT_REG_N_PIXELS))
        err_stat = int(self._pl.read(EXT_REG_ERR_STAT))
        n_dropped = (status >> 16) & 0xFFFF
        kp_ovf_mask = err_stat & 0xF
        arb_ovf_mask = (err_stat >> 4) & 0xF
        tlast_err = bool((err_stat >> 8) & 0x1)

        self._invalidate(self._buf_a)
        pkt = parse_frame_bytes(
            memoryview(self._buf_a[:rx_bytes]),
            source_label=f"dma0:frame{frame_id}",
            include_desc_hex=include_desc_hex,
            cull_max_features=cull_max_features,
        )
        elapsed_ms = (time.perf_counter() - t_start) * 1e3

        stats = ExtractStats(
            elapsed_ms=elapsed_ms,
            rx_bytes=rx_bytes,
            n_records=pkt.header.n_records,
            n_dropped=n_dropped,
            n_pixels=n_pixels,
            kp_ovf_mask=kp_ovf_mask,
            arb_ovf_mask=arb_ovf_mask,
            tlast_err=tlast_err,
        )
        return pkt, stats

    def match_job(
        self,
        job: Dict[str, Any],
        timeout_s: float = 2.0,
        unmap_train_indices: bool = True,
    ) -> Tuple[List[Tuple[int, int]], MatchStats]:
        n_train = int(job["n_train"])
        n_query = int(job["n_query"])
        th_dist = int(job.get("th_dist", CFG.MATCH_TH_DIST))
        one_to_one = bool(job.get("one_to_one", CFG.MATCH_ONE_TO_ONE))
        check_orient = bool(job.get("check_orient", CFG.MATCH_CHECK_ORIENT))

        t_start = time.perf_counter()
        if n_query == 0:
            return [], MatchStats(0.0, n_train, 0, 0, False)
        if n_train == 0:
            return [(-1, int(CFG.MATCH_DIST_NONE))] * n_query, MatchStats(0.0, 0, n_query, 0, False)

        stream_u64 = np.ascontiguousarray(job["stream_u64"], dtype="<u8")
        stream_bytes = stream_u64.view(np.uint8)
        if stream_bytes.nbytes > self._buf_b.nbytes:
            raise ValueError(f"Buffer-B DMA buffer too small: need {stream_bytes.nbytes} B")
        out_bytes = n_query * 4
        if out_bytes > self._buf_match.nbytes:
            raise ValueError(f"Match-out DMA buffer too small: need {out_bytes} B")

        self._buf_b[: stream_bytes.nbytes] = stream_bytes
        self._flush(self._buf_b)

        flags = (MAT_FLAG_ONE2ONE if one_to_one else 0) | (MAT_FLAG_ORIENT if check_orient else 0)
        self._pl.write(MAT_REG_N_TRAIN, n_train)
        self._pl.write(MAT_REG_N_QUERY, n_query)
        self._pl.write(MAT_REG_TH_DIST, th_dist)
        self._pl.write(MAT_REG_FLAGS, flags)

        # Arm S2MM BEFORE CTRL.start and MM2S
        self._dma1.arm_s2mm(self._phys_match, out_bytes)
        self._pl.write(MAT_REG_CTRL, MAT_CTRL_START)
        self._dma1.start_mm2s(self._phys_b, stream_bytes.nbytes)

        try:
            self._dma1.wait_mm2s(timeout_s)
            rx_bytes = self._dma1.wait_s2mm(timeout_s)
            t0 = time.monotonic()
            while True:
                ctrl = int(self._pl.read(MAT_REG_CTRL))
                if (ctrl & MAT_STAT_DONE) and not (ctrl & MAT_STAT_BUSY):
                    break
                if time.monotonic() - t0 > timeout_s:
                    raise VslamHardwareError(f"Matcher done timeout: CTRL=0x{ctrl:08x}")
        except Exception:
            self.abort_all()
            raise

        if rx_bytes != out_bytes:
            raise VslamHardwareError(f"Matcher S2MM byte mismatch: got {rx_bytes}, expected {out_bytes}")

        n_matches = int(self._pl.read(MAT_REG_N_MATCHES))
        cfg_clamp = bool(int(self._pl.read(MAT_REG_CTRL)) & MAT_STAT_CFG_CLAMP)

        self._invalidate(self._buf_match)
        raw_words = np.frombuffer(self._buf_match[:out_bytes].tobytes(), dtype="<u4")
        decoded = unpack_matcher_output(raw_words)
        if unmap_train_indices and "sorted_train_indices" in job:
            perm = job["sorted_train_indices"]
            decoded = [(-1 if idx < 0 else int(perm[idx]), dist) for idx, dist in decoded]

        elapsed_ms = (time.perf_counter() - t_start) * 1e3
        return decoded, MatchStats(elapsed_ms, n_train, n_query, n_matches, cfg_clamp)

    def abort_all(self) -> None:
        # Assert SW soft-abort (ST_ABORT_LAST / S_ABORT_LAST emit legal closing TLAST beats)
        try:
            self._pl.write(EXT_REG_CTRL, EXT_CTRL_ABORT)
            self._pl.write(MAT_REG_CTRL, MAT_CTRL_ABORT)
        finally:
            self._dma0.reset()
            self._dma1.reset()


# ---------------------------------------------------------------------------
# Backend 1: Kria KR260 PYNQ Driver
# ---------------------------------------------------------------------------
class PynqVslamDriver(_RegisterVslamDriverBase):
    """Kria KR260 / KV260 PYNQ driver (`Overlay` + `MMIO` + uncached `pynq.allocate`).

    Also accepts injected `overlay` / `alloc_fn` for host-side unit testing without PYNQ.
    """

    def __init__(
        self,
        bitfile: Optional[str] = None,
        download: bool = True,
        addr_32bit_only: bool = True,
        pl_ip_name: str = "vslam_pl_top_bd_0",
        dma0_ip_name: str = "axi_dma_0",
        dma1_ip_name: str = "axi_dma_1",
        overlay: Any = None,
        alloc_fn: Optional[Callable[..., Any]] = None,
    ) -> None:
        if overlay is None:
            if not bitfile:
                raise ValueError("PynqVslamDriver requires `bitfile` when `overlay` is not provided")
            try:
                from pynq import MMIO, Overlay, allocate  # type: ignore
            except ImportError as exc:
                raise ImportError(
                    "pynq package not found. Install Kria-PYNQ on KR260 Ubuntu "
                    "(install.sh -b KR260) or use `--backend uio` / `--backend mock`."
                ) from exc
            self._overlay = Overlay(bitfile, download=download)
            ip_dict = self._overlay.ip_dict
            pl_mmio = MMIO(ip_dict[pl_ip_name]["phys_addr"], ip_dict[pl_ip_name]["addr_range"])
            dma0_mmio = MMIO(ip_dict[dma0_ip_name]["phys_addr"], ip_dict[dma0_ip_name]["addr_range"])
            dma1_mmio = MMIO(ip_dict[dma1_ip_name]["phys_addr"], ip_dict[dma1_ip_name]["addr_range"])
            alloc = alloc_fn or allocate
        else:
            self._overlay = overlay
            pl_mmio = getattr(overlay, pl_ip_name)
            dma0_mmio = getattr(overlay, dma0_ip_name)
            dma1_mmio = getattr(overlay, dma1_ip_name)
            if alloc_fn is None:
                raise ValueError("Custom `overlay` requires `alloc_fn`")
            alloc = alloc_fn

        # Read IMG_DIM early so pixel buffer matches exact synthesized resolution
        dim = int(pl_mmio.read(EXT_REG_IMG_DIM))
        w = dim & 0xFFFF
        h = (dim >> 16) & 0xFFFF
        pix_bytes = max(1, w * h)

        self._pynq_bufs = [
            alloc(shape=(pix_bytes,), dtype=np.uint8, cacheable=False),
            alloc(shape=(MAX_BUF_A_BYTES,), dtype=np.uint8, cacheable=False),
            alloc(shape=(MAX_BUF_B_BYTES,), dtype=np.uint8, cacheable=False),
            alloc(shape=(MAX_MATCH_OUT_BYTES,), dtype=np.uint8, cacheable=False),
        ]
        super().__init__(
            pl_mmio=pl_mmio,
            dma0_mmio=dma0_mmio,
            dma1_mmio=dma1_mmio,
            buf_pix=(self._pynq_bufs[0], int(self._pynq_bufs[0].physical_address)),
            buf_a=(self._pynq_bufs[1], int(self._pynq_bufs[1].physical_address)),
            buf_b=(self._pynq_bufs[2], int(self._pynq_bufs[2].physical_address)),
            buf_match=(self._pynq_bufs[3], int(self._pynq_bufs[3].physical_address)),
            addr_32bit_only=addr_32bit_only,
            flush_fn=lambda b: b.flush() if hasattr(b, "flush") else None,
            invalidate_fn=lambda b: b.invalidate() if hasattr(b, "invalidate") else None,
        )

    def close(self) -> None:
        for b in getattr(self, "_pynq_bufs", []):
            if hasattr(b, "freebuffer"):
                b.freebuffer()
        self._pynq_bufs = []


# ---------------------------------------------------------------------------
# Backend 2: Linux UIO + u-dma-buf Driver (KR260 without PYNQ)
# ---------------------------------------------------------------------------
class _MmapMmio:
    """Minimal 32-bit little-endian MMIO view over a Linux `/dev/uio*` or `/dev/mem` mmap."""

    def __init__(self, dev_path: str, size: int, offset: int = 0) -> None:
        self._fd = os.open(dev_path, os.O_RDWR | os.O_SYNC)
        self._mm = mmap.mmap(self._fd, size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=offset)

    def read(self, offset: int) -> int:
        return struct.unpack_from("<I", self._mm, offset)[0]

    def write(self, offset: int, value: int) -> None:
        struct.pack_into("<I", self._mm, offset, int(value) & 0xFFFFFFFF)

    def close(self) -> None:
        if self._mm is not None:
            self._mm.close()
            self._mm = None
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None


class UioVslamDriver(_RegisterVslamDriverBase):
    """KR260 Linux driver using `/dev/uio*` (or `/dev/mem`) + `/dev/udmabuf0` (uncached O_SYNC).

    Partitions one contiguous `u-dma-buf` (>= 2 MB, e.g. 4 MB) into the 4 aligned DMA regions:
      - `[0x000000 ..]` `buf_pix`   (aligned 4 KB)
      - `[+pix      ..]` `buf_a`     (327,744 B, aligned 4 KB)
      - `[+buf_a    ..]` `buf_b`     (722,952 B, aligned 4 KB)
      - `[+buf_b    ..]` `buf_match` (32,768 B, aligned 4 KB)
    """

    def __init__(
        self,
        pl_uio: str = "/dev/uio2",
        dma0_uio: str = "/dev/uio0",
        dma1_uio: str = "/dev/uio1",
        udmabuf_name: str = "udmabuf0",
        addr_32bit_only: bool = True,
    ) -> None:
        sys_dir = f"/sys/class/u-dma-buf/{udmabuf_name}"
        with open(os.path.join(sys_dir, "phys_addr"), encoding="utf-8") as f:
            phys_base = int(f.read().strip(), 0)
        with open(os.path.join(sys_dir, "size"), encoding="utf-8") as f:
            buf_size = int(f.read().strip(), 0)

        self._pl_mmio = _MmapMmio(pl_uio, 0x1000)
        self._dma0_mmio = _MmapMmio(dma0_uio, 0x10000)
        self._dma1_mmio = _MmapMmio(dma1_uio, 0x10000)

        dim = self._pl_mmio.read(EXT_REG_IMG_DIM)
        w, h = dim & 0xFFFF, (dim >> 16) & 0xFFFF
        align4k = lambda n: (n + 4095) & ~4095
        sz_pix = align4k(max(4096, w * h))
        sz_a = align4k(MAX_BUF_A_BYTES)
        sz_b = align4k(MAX_BUF_B_BYTES)
        sz_m = align4k(MAX_MATCH_OUT_BYTES)
        total_need = sz_pix + sz_a + sz_b + sz_m
        if buf_size < total_need:
            self.close()
            raise VslamHardwareError(f"/dev/{udmabuf_name} too small ({buf_size} B < {total_need} B)")

        self._udma_fd = os.open(f"/dev/{udmabuf_name}", os.O_RDWR | os.O_SYNC)
        self._udma_mm = mmap.mmap(self._udma_fd, buf_size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        base_arr = np.frombuffer(self._udma_mm, dtype=np.uint8)

        off_pix = 0
        off_a = off_pix + sz_pix
        off_b = off_a + sz_a
        off_m = off_b + sz_b

        super().__init__(
            pl_mmio=self._pl_mmio,
            dma0_mmio=self._dma0_mmio,
            dma1_mmio=self._dma1_mmio,
            buf_pix=(base_arr[off_pix : off_pix + sz_pix], phys_base + off_pix),
            buf_a=(base_arr[off_a : off_a + sz_a], phys_base + off_a),
            buf_b=(base_arr[off_b : off_b + sz_b], phys_base + off_b),
            buf_match=(base_arr[off_m : off_m + sz_m], phys_base + off_m),
            addr_32bit_only=addr_32bit_only,
        )

    def close(self) -> None:
        for attr in ("_pl_mmio", "_dma0_mmio", "_dma1_mmio"):
            m = getattr(self, attr, None)
            if m is not None:
                m.close()
                setattr(self, attr, None)
        if getattr(self, "_udma_mm", None) is not None:
            self._udma_mm.close()
            self._udma_mm = None
        if getattr(self, "_udma_fd", None) is not None:
            os.close(self._udma_fd)
            self._udma_fd = None


# ---------------------------------------------------------------------------
# Backend 3: Bit-Exact Local Software Mock (Runs Today on Any Dev PC)
# ---------------------------------------------------------------------------
class MockVslamDriver(VslamFpgaDriver):
    """Bit-exact software emulation of `vslam_pl_top` for developing/testing PS code off-board."""

    def __init__(self, width: int = int(CFG.SIM_IMG_W), height: int = int(CFG.SIM_IMG_H)) -> None:
        from orb_pyramid_golden import build_pyramid
        from orb_frontend_golden import fast_score, gaussian7, nms3x3
        from orientation_only import HALF as ORI_HALF, OrientationModule
        from rbrief_python import make_pattern, rbrief as rbrief_desc
        from trig_decoder import decode_trig
        from vslam_pl_golden import orb_match_ref_py

        self.img_w = int(width)
        self.img_h = int(height)
        self._build_pyramid = build_pyramid
        self._fast_score = fast_score
        self._gaussian7 = gaussian7
        self._nms3x3 = nms3x3
        self._ori_half = ORI_HALF
        self._ori_mod = OrientationModule(
            n_sectors=int(CFG.N_SECT), rounding="paper", tan_frac_bits=int(CFG.ORIENT_TAN_FRAC)
        )
        self._pattern = make_pattern(seed=int(CFG.PATTERN_SEED))
        self._rbrief_desc = rbrief_desc
        self._decode_trig = decode_trig
        self._orb_match_ref = orb_match_ref_py
        self.abort_count = 0

    def probe(self) -> Dict[str, Any]:
        return {
            "width": self.img_w,
            "height": self.img_h,
            "ext_ctrl": 0,
            "mat_ctrl": 0,
        }

    def extract_frame(
        self,
        img_u8: np.ndarray,
        frame_id: int = 0,
        timestamp_ns: int = 0,
        thr: int = int(CFG.FAST_THR),
        timeout_s: float = 2.0,
        include_desc_hex: bool = True,
        cull_max_features: int = 0,
    ) -> Tuple[FramePacket, ExtractStats]:
        del timeout_s
        arr = np.ascontiguousarray(img_u8, dtype=np.uint8)
        if arr.ndim != 2 or arr.shape != (self.img_h, self.img_w):
            raise ValueError(f"MockVslamDriver expected shape ({self.img_h}, {self.img_w}), got {arr.shape}")

        t0 = time.perf_counter()
        pyr_rounding = "round" if int(CFG.PYR_ROUND) else "floor"
        pyr = self._build_pyramid(arr, levels=int(CFG.PYR_LEVELS), rounding=pyr_rounding)
        kps: List[Dict[str, Any]] = []
        descs: List[np.ndarray] = []
        for lvl, entry in enumerate(pyr):
            im_lvl = entry["img"]
            g = self._gaussian7(im_lvl)
            s = self._fast_score(im_lvl, int(thr))
            kps_raw = self._nms3x3(s)
            Gh, Gw = g.shape
            score_map = {}
            kps_g = []
            for x, y, sc in kps_raw:
                gx, gy = x - 3, y - 3
                if self._ori_half <= gx <= Gw - 1 - self._ori_half and self._ori_half <= gy <= Gh - 1 - self._ori_half:
                    kps_g.append((gx, gy))
                    score_map[(gx, gy)] = sc
            ori_results = self._ori_mod.process_image(g, keypoints=kps_g)
            g6 = (g >> 2).tolist()
            for r in ori_results:
                c_val, s_val = self._decode_trig(r.quadrant, r.sector)
                win37 = [
                    g6[row][r.x - self._ori_half : r.x + self._ori_half + 1]
                    for row in range(r.y - self._ori_half, r.y + self._ori_half + 1)
                ]
                d_int = self._rbrief_desc(win37, self._pattern, c_val, s_val)
                kps.append({
                    "x": r.x + 3,
                    "y": r.y + 3,
                    "level": lvl,
                    "score": score_map[(r.x, r.y)],
                    "quad": r.quadrant,
                    "sector": r.sector,
                    "angle_u16": angle_u16_from_quad_sec(r.quadrant, r.sector, n_sect=int(CFG.N_SECT)),
                })
                descs.append(np.frombuffer(int(d_int).to_bytes(32, "little"), dtype=np.uint8))

        n_dropped = max(0, len(kps) - MAX_RECORDS)
        if n_dropped > 0:
            kps = kps[:MAX_RECORDS]
            descs = descs[:MAX_RECORDS]
        desc_arr = np.vstack(descs) if descs else np.zeros((0, 32), dtype=np.uint8)

        # Round-trip through exact Buffer-A wire bytes just like DMA0 S2MM
        wire_blob = serialize_frame_bytes(
            self.img_w,
            self.img_h,
            kps,
            desc_arr,
            frame_id=frame_id,
            timestamp_ns=timestamp_ns,
            n_dropped=n_dropped,
        )
        pkt = parse_frame_bytes(
            wire_blob,
            source_label=f"mock:frame{frame_id}",
            include_desc_hex=include_desc_hex,
            cull_max_features=cull_max_features,
        )
        elapsed_ms = (time.perf_counter() - t0) * 1e3
        stats = ExtractStats(
            elapsed_ms=elapsed_ms,
            rx_bytes=len(wire_blob),
            n_records=pkt.header.n_records,
            n_dropped=n_dropped,
            n_pixels=self.img_w * self.img_h,
            kp_ovf_mask=0,
            arb_ovf_mask=0,
            tlast_err=False,
        )
        return pkt, stats

    def match_job(
        self,
        job: Dict[str, Any],
        timeout_s: float = 2.0,
        unmap_train_indices: bool = True,
    ) -> Tuple[List[Tuple[int, int]], MatchStats]:
        del timeout_s
        t0 = time.perf_counter()
        n_train = int(job["n_train"])
        n_query = int(job["n_query"])
        if n_query == 0:
            return [], MatchStats(0.0, n_train, 0, 0, False)
        if n_train == 0:
            return [(-1, int(CFG.MATCH_DIST_NONE))] * n_query, MatchStats(0.0, 0, n_query, 0, False)

        # Unpack train/query records directly from Buffer-B wire stream to mirror orb_match_core
        stream = np.ascontiguousarray(job["stream_u64"], dtype="<u8")
        lim_len = int(CFG.MATCH_LIM_LEN)
        ratio_lim = [int(v) & 0x1FF for v in stream[:lim_len]]
        off = lim_len
        train_recs: List[Dict[str, Any]] = []
        train_meta: List[int] = []
        for _ in range(n_train):
            d_arr = np.frombuffer(stream[off : off + 4].tobytes(), dtype=np.uint8).copy()
            train_recs.append({"desc_bytes": d_arr})
            train_meta.append(int(stream[off + 4]))
            off += 5
        query_recs: List[Dict[str, Any]] = []
        query_m0: List[int] = []
        query_m1: List[int] = []
        for _ in range(n_query):
            d_arr = np.frombuffer(stream[off : off + 4].tobytes(), dtype=np.uint8).copy()
            query_recs.append({"desc_bytes": d_arr})
            query_m0.append(int(stream[off + 4]))
            query_m1.append(int(stream[off + 5]))
            off += 6

        m_idx, m_dist, _histo = self._orb_match_ref(
            train_recs,
            train_meta,
            query_recs,
            query_m0,
            query_m1,
            int(job.get("th_dist", CFG.MATCH_TH_DIST)),
            ratio_lim,
            1 if bool(job.get("one_to_one", CFG.MATCH_ONE_TO_ONE)) else 0,
            1 if bool(job.get("check_orient", CFG.MATCH_CHECK_ORIENT)) else 0,
        )
        raw_words = [
            ((int(d) & 0xFFFF) << 16) | (0xFFFF if int(idx) < 0 else (int(idx) & 0xFFFF))
            for idx, d in zip(m_idx, m_dist)
        ]
        decoded = unpack_matcher_output(raw_words)
        n_matches = sum(1 for idx, _ in decoded if idx >= 0)
        if unmap_train_indices and "sorted_train_indices" in job:
            perm = job["sorted_train_indices"]
            decoded = [(-1 if idx < 0 else int(perm[idx]), dist) for idx, dist in decoded]

        elapsed_ms = (time.perf_counter() - t0) * 1e3
        return decoded, MatchStats(elapsed_ms, n_train, n_query, n_matches, False)

    def abort_all(self) -> None:
        self.abort_count += 1

    def close(self) -> None:
        return None


def create_driver(
    backend: str = "mock",
    bitfile: Optional[str] = None,
    width: int = int(CFG.SIM_IMG_W),
    height: int = int(CFG.SIM_IMG_H),
    **kwargs: Any,
) -> VslamFpgaDriver:
    """Factory creating a `mock`, `pynq`, or `uio` VslamFpgaDriver."""
    b = backend.lower().strip()
    if b == "mock":
        return MockVslamDriver(width=width, height=height)
    if b == "pynq":
        return PynqVslamDriver(bitfile=bitfile, **kwargs)
    if b == "uio":
        return UioVslamDriver(**kwargs)
    raise ValueError(f"Unknown backend '{backend}'; choose from 'mock', 'pynq', 'uio'")
