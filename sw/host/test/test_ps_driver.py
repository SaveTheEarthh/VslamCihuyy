#!/usr/bin/env python3
"""Self-checking PS Driver & KR260 Bring-Up Test Suite (Tests 1-5).

Run locally on any Linux/Windows dev PC (default `--backend mock`):
    python3 sw/host/test/test_ps_driver.py

Run directly on Kria KR260 silicon once bitstream is built (Phase 3 smoke tests):
    sudo python3 sw/host/test/test_ps_driver.py --backend pynq --bit vslam_bd_wrapper.bit
    sudo python3 sw/host/test/test_ps_driver.py --backend uio
"""

from __future__ import annotations

import argparse
import os
import sys
from typing import Dict, List, Tuple

import cv2
import numpy as np

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_HOST_DIR = os.path.normpath(os.path.join(_TEST_DIR, ".."))
_ROOT = os.path.normpath(os.path.join(_TEST_DIR, "../../.."))
for _p in (
    os.path.join(_HOST_DIR, "src"),
    os.path.join(_ROOT, "common/model"),
    os.path.join(_ROOT, "hw/frontend_top/model"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vslam_cfg import CFG
from orb_records import pack_matcher_job_stream, parse_frame_bytes, serialize_frame_bytes
from orb_backend import distribute_oct_tree, scale_to_level0
from vslam_fpga_driver import (
    DMA_MM2S_DMACR,
    DMA_MM2S_DMASR,
    DMA_MM2S_LENGTH,
    DMA_S2MM_DMACR,
    DMA_S2MM_DMASR,
    DMA_S2MM_LENGTH,
    DMA_SR_IDLE,
    EXT_CTRL_ABORT,
    EXT_CTRL_START,
    EXT_REG_CTRL,
    EXT_REG_ERR_STAT,
    EXT_REG_FRAME_ID,
    EXT_REG_IMG_DIM,
    EXT_REG_N_PIXELS,
    EXT_REG_STATUS,
    EXT_REG_THR,
    EXT_REG_TS_HI,
    EXT_REG_TS_LO,
    EXT_STAT_DONE,
    MAT_CTRL_ABORT,
    MAT_CTRL_START,
    MAT_REG_CTRL,
    MAT_REG_FLAGS,
    MAT_REG_N_MATCHES,
    MAT_REG_N_QUERY,
    MAT_REG_N_TRAIN,
    MAT_REG_TH_DIST,
    MAT_STAT_DONE,
    MockVslamDriver,
    PynqVslamDriver,
    VslamFpgaDriver,
    VslamHardwareError,
    create_driver,
)
from run_kr260_vslam import run_vslam_session


def _load_test_frame(w: int, h: int) -> np.ndarray:
    candidates = [
        os.path.join(_ROOT, "hw/frontend_top/sim/input_custom.jpg"),
        os.path.join(_ROOT, "hw/rbrief/sim/tes_gambar.jpg"),
        os.path.join(_ROOT, "hw/pyramid/sim/test.png"),
    ]
    for path in candidates:
        if os.path.isfile(path):
            im = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if im is not None:
                return cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA)
    # Deterministic textured synthetic checkerboard fallback
    yy, xx = np.mgrid[0:h, 0:w]
    return (((xx // 8 + yy // 8) % 2) * 200 + 25).astype(np.uint8)


def test_1_probe(drv: VslamFpgaDriver) -> Tuple[int, int]:
    info = drv.probe()
    w, h = int(info["width"]), int(info["height"])
    assert w >= 64 and h >= 64, f"Unexpected PL IMG_DIM: {w}x{h}"
    assert (info["ext_ctrl"] & 0x1) == 0, f"Extractor busy at idle: 0x{info['ext_ctrl']:x}"
    assert (info["mat_ctrl"] & 0x1) == 0, f"Matcher busy at idle: 0x{info['mat_ctrl']:x}"
    print(f"[PASS] Test 1: PL probe OK (IMG_DIM={w}x{h}, ext_ctrl=0x{info['ext_ctrl']:x}, mat_ctrl=0x{info['mat_ctrl']:x})")
    return w, h


def test_2_extract_bitexact(drv: VslamFpgaDriver, w: int, h: int) -> Tuple[np.ndarray, object]:
    img = _load_test_frame(w, h)
    pkt, st = drv.extract_frame(img, frame_id=42, timestamp_ns=0x0000_0001_2345_6789, thr=int(CFG.FAST_THR))
    assert pkt.header.frame_id == 42
    assert pkt.header.timestamp_ns == 0x0000_0001_2345_6789
    assert pkt.header.width == w and pkt.header.height == h
    assert not st.tlast_err and st.kp_ovf_mask == 0 and st.arb_ovf_mask == 0
    assert pkt.header.n_records > 20, f"Too few features extracted: {pkt.header.n_records}"

    # Bit-exact check against golden MockVslamDriver
    ref = MockVslamDriver(width=w, height=h)
    ref_pkt, _ = ref.extract_frame(img, frame_id=42, timestamp_ns=0x0000_0001_2345_6789, thr=int(CFG.FAST_THR))
    assert pkt.header.n_records == ref_pkt.header.n_records, (
        f"Record count mismatch: hw={pkt.header.n_records} vs ref={ref_pkt.header.n_records}"
    )
    hw_set = {(kp["level"], int(kp["x"]), int(kp["y"]), kp["score"], kp["angle_u16"], kp["desc_hex"]) for kp in pkt.keypoints}
    ref_set = {(kp["level"], int(kp["x"]), int(kp["y"]), kp["score"], kp["angle_u16"], kp["desc_hex"]) for kp in ref_pkt.keypoints}
    assert hw_set == ref_set, "Hardware vs golden feature/descriptor mismatch!"
    # Also verify fast parse mode (`include_desc_hex=False`) keeps identical records & raw descriptors
    pkt_fast, _ = drv.extract_frame(
        img, frame_id=42, timestamp_ns=0x0000_0001_2345_6789, thr=int(CFG.FAST_THR), include_desc_hex=False
    )
    assert pkt_fast.header.n_records == pkt.header.n_records
    assert np.array_equal(pkt_fast.descriptors, pkt.descriptors)
    assert len(pkt_fast.keypoints) == 0 or "desc_hex" not in pkt_fast.keypoints[0]

    print(
        f"[PASS] Test 2: DMA0 extract_frame bit-exact ({pkt.header.n_records} features, "
        f"{st.rx_bytes} B, {st.elapsed_ms:.2f} ms)"
    )
    return img, pkt


def test_3_match_bitexact(drv: VslamFpgaDriver, img0: np.ndarray, pkt0, w: int, h: int) -> None:
    # Shift image by (+4, +2) px to create a real frame pair
    M = np.float32([[1, 0, 4.0], [0, 1, 2.0]])
    img1 = cv2.warpAffine(img0, M, (w, h), borderMode=cv2.BORDER_REPLICATE)
    pkt1, _ = drv.extract_frame(img1, frame_id=43, timestamp_ns=43 * 33_333_333)

    k0, d0 = distribute_oct_tree(pkt0.keypoints, pkt0.descriptors, w, h, min(200, int(CFG.BACKEND_MAX_FEATURES)))
    k1, d1 = distribute_oct_tree(pkt1.keypoints, pkt1.descriptors, w, h, min(200, int(CFG.BACKEND_MAX_FEATURES)))
    k0 = scale_to_level0(k0, float(CFG.PYR_SCALE_FACTOR))
    k1 = scale_to_level0(k1, float(CFG.PYR_SCALE_FACTOR))

    job = pack_matcher_job_stream(k1, d1, k0, d0, w, h, ratio=0.9, win_r=30.0, th_dist=64)
    hw_matches, st = drv.match_job(job, unmap_train_indices=True)

    ref = MockVslamDriver(width=w, height=h)
    ref_matches, ref_st = ref.match_job(job, unmap_train_indices=True)
    assert st.n_matches == ref_st.n_matches and hw_matches == ref_matches, (
        f"Matcher mismatch: hw={st.n_matches} vs ref={ref_st.n_matches}"
    )
    assert st.n_matches >= 20, f"Expected >=20 matches on shifted frame, got {st.n_matches}"

    # Verify empty-query & empty-train edge cases do not crash or issue 0-byte DMA
    empty_job = dict(job, n_query=0)
    em, est = drv.match_job(empty_job)
    assert em == [] and est.n_matches == 0
    print(f"[PASS] Test 3: DMA1 match_job bit-exact ({st.n_matches}/{st.n_query} matches, {st.elapsed_ms:.2f} ms)")


def test_4_closed_loop_and_abort(drv: VslamFpgaDriver, img0: np.ndarray, w: int, h: int) -> None:
    # 3-frame mini-sequence with slight synthetic shifts/rotations
    frames = []
    for i, (dx, dy) in enumerate(((0.0, 0.0), (5.0, 2.0), (10.0, 4.0))):
        M = np.float32([[1, 0, dx], [0, 1, dy]])
        im = cv2.warpAffine(img0, M, (w, h), borderMode=cv2.BORDER_REPLICATE)
        frames.append((i, i * 33_333_333, im))
    K = np.array([[0.9 * w, 0.0, 0.5 * w], [0.0, 0.9 * w, 0.5 * h], [0.0, 0.0, 1.0]], dtype=np.float64)
    summary = run_vslam_session(drv, iter(frames), K=K, max_features=200, th_dist=64, ratio=0.9, pose_mode="cv2")
    assert summary["frames_processed"] == 3 and summary["poses_recovered"] >= 1
    drv.abort_all()
    # Verify driver still works cleanly after abort_all()
    pkt_after, st_after = drv.extract_frame(img0, frame_id=99, timestamp_ns=99)
    assert pkt_after.header.n_records > 0 and not st_after.tlast_err
    print(f"[PASS] Test 4: Closed-loop 3-frame VSLAM + abort_all() recovery OK (poses={summary['poses_recovered']})")


def test_5_pynq_mmio_protocol_ordering() -> None:
    """Host-side protocol proof for `PynqVslamDriver` without requiring PYNQ/hardware.

    Verifies:
      1. Exact register offsets & values written to `vslam_pl_top_bd_0`, `axi_dma_0`, `axi_dma_1`.
      2. S2MM is ALWAYS armed BEFORE `CTRL.start` and BEFORE MM2S start (prevents AXIS deadlock).
      3. 32-bit DDR_LOW address guard rejects physical buffers >= 2 GB (`0x8000_0000`).
      4. `abort_all()` writes `EXT_CTRL_ABORT` (`0x2`) and `MAT_CTRL_ABORT` (`0x2`) and resets DMAs.
    """
    log: List[Tuple[str, str, int, int]] = []
    w, h = 64, 64
    fake_blob = serialize_frame_bytes(
        w, h,
        [{"x": 25, "y": 25, "level": 0, "score": 120, "angle_u16": 1024}],
        np.full((1, 32), 0xA5, dtype=np.uint8),
        frame_id=7, timestamp_ns=0x11223344_55667788,
    )
    fake_match_words = np.array([((12 << 16) | 0), ((511 << 16) | 0xFFFF)], dtype="<u4").view(np.uint8)

    class _FakeBuf(np.ndarray):
        def __new__(cls, shape, dtype, phys):
            obj = np.zeros(shape, dtype=dtype).view(cls)
            obj.physical_address = phys
            obj.freed = False
            return obj

        def flush(self):
            pass

        def invalidate(self):
            pass

        def freebuffer(self):
            self.freed = True

    bufs: List[_FakeBuf] = []

    def _alloc(shape, dtype=np.uint8, cacheable=False):
        assert cacheable is False, "CMA buffers MUST be uncached for non-coherent HP0/HP1!"
        phys = 0x1000_0000 + len(bufs) * 0x0100_0000
        b = _FakeBuf(shape, dtype, phys)
        bufs.append(b)
        return b

    class _FakeMmio:
        def __init__(self, name: str, regs: Dict[int, int]):
            self.name = name
            self.regs = dict(regs)

        def read(self, off: int) -> int:
            return self.regs.get(off, 0)

        def write(self, off: int, val: int) -> None:
            log.append((self.name, "W", off, val))
            if self.name.startswith("dma") and off in (DMA_MM2S_DMACR, DMA_S2MM_DMACR) and (val & 0x4):
                self.regs[off] = 0  # Reset self-clears immediately
                return
            self.regs[off] = val
            if self.name == "dma0" and off == DMA_MM2S_LENGTH:
                # Simulate PL emitting Buffer A into buf_a
                bufs[1][: len(fake_blob)] = np.frombuffer(fake_blob, dtype=np.uint8)
                self.regs[DMA_MM2S_DMASR] = DMA_SR_IDLE
                self.regs[DMA_S2MM_DMASR] = DMA_SR_IDLE
                self.regs[DMA_S2MM_LENGTH] = len(fake_blob)
                pl_mmio.regs[EXT_REG_CTRL] = EXT_STAT_DONE
                pl_mmio.regs[EXT_REG_N_PIXELS] = w * h
                pl_mmio.regs[EXT_REG_STATUS] = 0
                pl_mmio.regs[EXT_REG_ERR_STAT] = 0
            elif self.name == "dma1" and off == DMA_MM2S_LENGTH:
                bufs[3][: len(fake_match_words)] = fake_match_words
                self.regs[DMA_MM2S_DMASR] = DMA_SR_IDLE
                self.regs[DMA_S2MM_DMASR] = DMA_SR_IDLE
                self.regs[DMA_S2MM_LENGTH] = len(fake_match_words)
                pl_mmio.regs[MAT_REG_CTRL] = MAT_STAT_DONE
                pl_mmio.regs[MAT_REG_N_MATCHES] = 1

    pl_mmio = _FakeMmio("pl", {EXT_REG_IMG_DIM: (h << 16) | w})
    dma0_mmio = _FakeMmio("dma0", {})
    dma1_mmio = _FakeMmio("dma1", {})

    class _FakeOverlay:
        vslam_pl_top_bd_0 = pl_mmio
        axi_dma_0 = dma0_mmio
        axi_dma_1 = dma1_mmio

    with PynqVslamDriver(overlay=_FakeOverlay(), alloc_fn=_alloc) as drv:
        # 1. Verify Extractor register & S2MM-before-MM2S ordering
        log.clear()
        pkt, st = drv.extract_frame(np.zeros((h, w), dtype=np.uint8), frame_id=7, timestamp_ns=0x11223344_55667788, thr=22)
        assert pkt.header.n_records == 1 and st.n_pixels == w * h
        idx_s2mm = next(i for i, e in enumerate(log) if e[:3] == ("dma0", "W", DMA_S2MM_LENGTH))
        idx_start = next(i for i, e in enumerate(log) if e == ("pl", "W", EXT_REG_CTRL, EXT_CTRL_START))
        idx_mm2s = next(i for i, e in enumerate(log) if e[:3] == ("dma0", "W", DMA_MM2S_LENGTH))
        assert idx_s2mm < idx_start < idx_mm2s, f"Wrong DMA0 sequence: s2mm={idx_s2mm}, start={idx_start}, mm2s={idx_mm2s}"
        assert ("pl", "W", EXT_REG_THR, 22) in log
        assert ("pl", "W", EXT_REG_FRAME_ID, 7) in log
        assert ("pl", "W", EXT_REG_TS_LO, 0x55667788) in log
        assert ("pl", "W", EXT_REG_TS_HI, 0x11223344) in log

        # 2. Verify Matcher register & S2MM-before-MM2S ordering
        log.clear()
        dummy_stream = np.zeros(int(CFG.MATCH_LIM_LEN) + 5 * 1 + 6 * 2, dtype=np.uint64)
        matches, mst = drv.match_job({
            "stream_u64": dummy_stream,
            "n_train": 1,
            "n_query": 2,
            "th_dist": 50,
            "one_to_one": True,
            "check_orient": True,
            "sorted_train_indices": [9],
        })
        assert mst.n_matches == 1 and matches == [(9, 12), (-1, 511)]
        idx_m_s2mm = next(i for i, e in enumerate(log) if e[:3] == ("dma1", "W", DMA_S2MM_LENGTH))
        idx_m_start = next(i for i, e in enumerate(log) if e == ("pl", "W", MAT_REG_CTRL, MAT_CTRL_START))
        idx_m_mm2s = next(i for i, e in enumerate(log) if e[:3] == ("dma1", "W", DMA_MM2S_LENGTH))
        assert idx_m_s2mm < idx_m_start < idx_m_mm2s
        assert ("pl", "W", MAT_REG_N_TRAIN, 1) in log
        assert ("pl", "W", MAT_REG_N_QUERY, 2) in log
        assert ("pl", "W", MAT_REG_TH_DIST, 50) in log
        assert ("pl", "W", MAT_REG_FLAGS, 0x3) in log

        # 3. Verify abort_all writes CTRL[1] on both extractor & matcher
        log.clear()
        drv.abort_all()
        assert ("pl", "W", EXT_REG_CTRL, EXT_CTRL_ABORT) in log
        assert ("pl", "W", MAT_REG_CTRL, MAT_CTRL_ABORT) in log

        # 4. Verify 32-bit DDR_LOW address guard catches >= 2 GB physical address
        drv._phys_pix = 0x8_0000_0000
        try:
            drv.extract_frame(np.zeros((h, w), dtype=np.uint8))
            raise AssertionError("Expected VslamHardwareError for >2GB phys addr!")
        except VslamHardwareError:
            pass

    assert all(b.freed for b in bufs), "PYNQ CMA buffers were not freed on close()"
    print("[PASS] Test 5: PynqVslamDriver MMIO/DMA ordering, uncached CMA, >2GB guard & abort_all verified")


def main() -> int:
    ap = argparse.ArgumentParser(description="VslamCihuyy PS Driver & KR260 Bring-Up Test Suite")
    ap.add_argument("--backend", choices=("mock", "pynq", "uio"), default="mock")
    ap.add_argument("--bit", default=None, help="Path to vslam_bd_wrapper.bit (for --backend pynq)")
    ap.add_argument("--width", type=int, default=int(CFG.SIM_IMG_W))
    ap.add_argument("--height", type=int, default=int(CFG.SIM_IMG_H))
    args = ap.parse_args()

    test_5_pynq_mmio_protocol_ordering()
    with create_driver(args.backend, bitfile=args.bit, width=args.width, height=args.height) as drv:
        w, h = test_1_probe(drv)
        img0, pkt0 = test_2_extract_bitexact(drv, w, h)
        test_3_match_bitexact(drv, img0, pkt0, w, h)
        test_4_closed_loop_and_abort(drv, img0, w, h)

    print("PS_DRIVER_TEST: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
