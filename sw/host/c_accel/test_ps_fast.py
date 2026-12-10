#!/usr/bin/env python3
"""Self-checking parity & benchmark suite for sw/host/c_accel/libvslam_ps_fast.so."""

from __future__ import annotations

import os
import sys
import time

import numpy as np

_ACCEL_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.normpath(os.path.join(_ACCEL_DIR, "../../.."))
_HOST_SRC = os.path.join(_ROOT, "sw/host/src")
for _p in (_ACCEL_DIR, _HOST_SRC, os.path.join(_ROOT, "common/model")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ps_fast_accel as c_acc
from orb_backend import distribute_oct_tree, scale_to_level0, undistort_points
from orb_records import pack_matcher_job_stream, parse_frame_bytes, serialize_frame_bytes
from vslam_cfg import CFG


def _force_py(disable: bool) -> None:
    if disable:
        os.environ["VSLAM_DISABLE_C_ACCEL"] = "1"
    else:
        os.environ.pop("VSLAM_DISABLE_C_ACCEL", None)


def test_1_frame0_rtl_parity() -> None:
    _force_py(False)
    assert c_acc.is_available(), "libvslam_ps_fast.so is not built"

    rtl_bin = os.path.join(_ROOT, "sw/host/data/frame0_rtl.bin")
    with open(rtl_bin, "rb") as fh:
        blob = fh.read()
    pkt = parse_frame_bytes(blob, source_label="frame0_rtl.bin", include_desc_hex=False)

    for max_f in (180, 450):
        _force_py(True)
        py_kps, py_descs = distribute_oct_tree(pkt.keypoints, pkt.descriptors, pkt.header.width, pkt.header.height, max_f)
        _force_py(False)

        res = c_acc.parse_and_cull_buf_a_fast(blob, max_f, float(CFG.PYR_SCALE_FACTOR), source_label="frame0_rtl.bin")
        assert res is not None
        hdr_t, c_kps, c_descs = res
        assert hdr_t[2] == pkt.header.n_records
        assert len(c_kps) == len(py_kps)
        assert np.array_equal(c_descs, py_descs)
        for pk, ck in zip(py_kps, c_kps):
            assert (pk["x"], pk["y"], pk["level"], pk["score"], pk["angle_u16"]) == (
                ck["x"], ck["y"], ck["level"], ck["score"], ck["angle_u16"]
            )
    print("[PASS] Test 1: frame0_rtl.bin parse + OctTree bit-exact vs pure Python (180 & 450 kps)")


def test_2_dense_640x480_speed_and_parity() -> None:
    rng = np.random.default_rng(12345)
    n_raw = 6000
    w, h = 640, 480
    kps = []
    for i in range(n_raw):
        lvl = int(rng.integers(0, 4))
        s = float(CFG.PYR_SCALE_FACTOR) ** lvl
        kps.append({
            "x": float(rng.integers(10, int(w / s) - 10)),
            "y": float(rng.integers(10, int(h / s) - 10)),
            "level": lvl,
            "valid": True,
            "score": int(rng.integers(20, 2500)),
            "angle_u16": int(rng.integers(0, 65536)),
        })
    descs = rng.integers(0, 256, size=(n_raw, 32), dtype=np.uint8)
    blob = serialize_frame_bytes(w, h, kps, descs, frame_id=7, timestamp_ns=987654321)

    K = np.array([[517.306408, 0.0, 318.643040], [0.0, 516.469215, 255.313989], [0.0, 0.0, 1.0]], dtype=np.float64)
    dist = (0.262383, -0.953104, -0.005358, 0.002628, 1.163314)

    # Pure Python timing + reference
    _force_py(True)
    t0 = time.perf_counter()
    py_pkt = parse_frame_bytes(blob, include_desc_hex=False)
    py_kps, py_descs = distribute_oct_tree(py_pkt.keypoints, py_pkt.descriptors, w, h, 450)
    py_kps = scale_to_level0(py_kps, float(CFG.PYR_SCALE_FACTOR))
    pts_raw = np.array([[kp["x_l0"], kp["y_l0"]] for kp in py_kps], dtype=np.float64)
    py_un = undistort_points(pts_raw, K, dist, iters=int(CFG.UNDISTORT_ITERS))
    py_ms = (time.perf_counter() - t0) * 1e3

    # C++ accelerated timing + output
    _force_py(False)
    t1 = time.perf_counter()
    res = c_acc.parse_and_cull_buf_a_fast(blob, 450, float(CFG.PYR_SCALE_FACTOR), K=K, dist_coeffs=dist, undistort_iters=int(CFG.UNDISTORT_ITERS))
    c_ms = (time.perf_counter() - t1) * 1e3
    assert res is not None
    hdr_t, c_kps, c_descs = res
    assert hdr_t[2] == n_raw and len(c_kps) == len(py_kps)
    assert np.array_equal(c_descs, py_descs)

    c_un = np.array([[kp["x_l0"], kp["y_l0"]] for kp in c_kps], dtype=np.float64)
    max_err = float(np.max(np.abs(c_un - py_un)))
    assert max_err < 1e-12, f"undistort max error {max_err}"
    for pk, ck in zip(py_kps, c_kps):
        assert (pk["x"], pk["y"], pk["level"], pk["score"], pk["angle_u16"]) == (
            ck["x"], ck["y"], ck["level"], ck["score"], ck["angle_u16"]
        )
    print(f"[PASS] Test 2: 640x480 ({n_raw}->450 kps + undistort): max_err={max_err:.2e} px | py={py_ms:.2f}ms vs cpp={c_ms:.2f}ms ({py_ms/max(c_ms,1e-6):.1f}x)")


def test_3_pack_matcher_job_parity() -> None:
    rng = np.random.default_rng(999)
    n_tr, n_q = 450, 450
    w, h = 640, 480

    def _mk_kps(n: int):
        out = []
        for _ in range(n):
            out.append({
                "x_l0": float(rng.uniform(-12.5, w + 12.5)),
                "y_l0": float(rng.uniform(-8.5, h + 8.5)),
                "angle_u16": int(rng.integers(0, 65536)),
                "level": int(rng.integers(0, 4)),
            })
        return out

    tr_kps = _mk_kps(n_tr)
    q_kps = _mk_kps(n_q)
    tr_d = rng.integers(0, 256, size=(n_tr, 32), dtype=np.uint8)
    q_d = rng.integers(0, 256, size=(n_q, 32), dtype=np.uint8)

    _force_py(True)
    t0 = time.perf_counter()
    py_job = pack_matcher_job_stream(tr_kps, tr_d, q_kps, q_d, w, h, ratio=0.9, win_r=100.0, th_dist=50)
    py_ms = (time.perf_counter() - t0) * 1e3

    _force_py(False)
    t1 = time.perf_counter()
    c_job = c_acc.pack_matcher_job_stream_fast(
        tr_kps, tr_d, q_kps, q_d, w, h,
        ratio=0.9, win_r=100.0, th_dist=50,
        one_to_one=bool(CFG.MATCH_ONE_TO_ONE), check_orient=bool(CFG.MATCH_CHECK_ORIENT),
        use_window=True, same_level_only=True,
        grid_w=int(CFG.BUF_B_GRID_W), grid_h=int(CFG.BUF_B_GRID_H), pyr_levels=int(CFG.PYR_LEVELS),
    )
    c_ms = (time.perf_counter() - t1) * 1e3
    assert c_job is not None
    assert np.array_equal(c_job["stream_u64"], py_job["stream_u64"])
    assert np.array_equal(c_job["train_meta_u64"], py_job["train_meta_u64"])
    assert np.array_equal(c_job["train_descs_sorted"], py_job["train_descs_sorted"])
    assert c_job["sorted_train_indices"] == py_job["sorted_train_indices"]
    assert c_job["query_meta0"] == py_job["query_meta0"]
    assert c_job["query_meta1"] == py_job["query_meta1"]

    # Overflow guard check (must raise ValueError identically to Python)
    bad_tr = [{"x_l0": 5000.0, "y_l0": 10.0, "angle_u16": 0, "level": 0}]
    try:
        c_acc.pack_matcher_job_stream_fast(
            bad_tr, tr_d[:1], q_kps[:1], q_d[:1], w, h,
            0.9, 100.0, 50, True, True, True, True, 64, 48, 4,
        )
        raise AssertionError("Expected ValueError for Q11.8 overflow")
    except ValueError:
        pass

    print(f"[PASS] Test 3: Buffer-B pack (450x450) bit-exact vs Python | py={py_ms:.2f}ms vs cpp={c_ms:.2f}ms ({py_ms/max(c_ms,1e-6):.1f}x)")


def main() -> int:
    test_1_frame0_rtl_parity()
    test_2_dense_640x480_speed_and_parity()
    test_3_pack_matcher_job_parity()
    print("PS_FAST_ACCEL_TEST: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
