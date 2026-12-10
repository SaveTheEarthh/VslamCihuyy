#!/usr/bin/env python3
"""Optional C++17 ctypes accelerator for sw/host/src/ with automatic pure-Python fallback.

Disable explicitly via `VSLAM_DISABLE_C_ACCEL=1`.
"""

from __future__ import annotations

import ctypes
import os
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

_ACCEL_DIR = os.path.dirname(os.path.abspath(__file__))
_LIB_PATH = os.path.join(_ACCEL_DIR, "libvslam_ps_fast.so")
_ANG_SCALE = 360.0 / 65536.0

_LIB: Optional[ctypes.CDLL] = None
_LOAD_ATTEMPTED = False


def _load_lib() -> Optional[ctypes.CDLL]:
    global _LIB, _LOAD_ATTEMPTED
    if os.environ.get("VSLAM_DISABLE_C_ACCEL", "0").strip().lower() in ("1", "true", "yes", "on"):
        return None
    if _LOAD_ATTEMPTED:
        return _LIB
    _LOAD_ATTEMPTED = True
    if not os.path.isfile(_LIB_PATH):
        return None
    try:
        lib = ctypes.CDLL(_LIB_PATH)
        lib.vslam_oct_tree_cull.restype = ctypes.c_int32
        lib.vslam_oct_tree_cull.argtypes = [
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.POINTER(ctypes.c_int32),
        ]

        lib.vslam_undistort_points.restype = None
        lib.vslam_undistort_points.argtypes = [
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int32,
            ctypes.POINTER(ctypes.c_double),
        ]

        lib.vslam_parse_and_cull_buf_a.restype = ctypes.c_int32
        lib.vslam_parse_and_cull_buf_a.argtypes = [
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_uint64,
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_int32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint16),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int32,
        ]

        lib.vslam_pack_matcher_job.restype = ctypes.c_int32
        lib.vslam_pack_matcher_job.argtypes = [
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int32,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_float,
            ctypes.c_double,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_int32),
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint8),
        ]
        _LIB = lib
    except OSError:
        _LIB = None
    return _LIB


def is_available() -> bool:
    return _load_lib() is not None


def _as_ptr_f64(arr: np.ndarray) -> ctypes.POINTER(ctypes.c_double):
    return arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def _as_ptr_i32(arr: np.ndarray) -> ctypes.POINTER(ctypes.c_int32):
    return arr.ctypes.data_as(ctypes.POINTER(ctypes.c_int32))


def _as_ptr_u8(arr: np.ndarray) -> ctypes.POINTER(ctypes.c_uint8):
    return arr.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))


def _as_ptr_u64(arr: np.ndarray) -> ctypes.POINTER(ctypes.c_uint64):
    return arr.ctypes.data_as(ctypes.POINTER(ctypes.c_uint64))


def oct_tree_cull_indices(
    keypoints: List[Dict],
    width: int,
    height: int,
    max_features: int,
) -> Optional[List[int]]:
    lib = _load_lib()
    if lib is None:
        return None
    n = len(keypoints)
    if n == 0:
        return []
    if max_features <= 0 or n <= max_features:
        return list(range(n))

    xs = np.array([kp["x"] for kp in keypoints], dtype=np.float64)
    ys = np.array([kp["y"] for kp in keypoints], dtype=np.float64)
    scores = np.array([kp["score"] for kp in keypoints], dtype=np.int32)
    out = np.empty(n, dtype=np.int32)
    n_kept = lib.vslam_oct_tree_cull(
        _as_ptr_f64(xs), _as_ptr_f64(ys), _as_ptr_i32(scores),
        int(n), int(width), int(height), int(max_features), _as_ptr_i32(out),
    )
    if n_kept < 0:
        raise RuntimeError(f"vslam_oct_tree_cull failed ({n_kept})")
    return out[:n_kept].tolist()


def undistort_points_fast(
    pts: np.ndarray,
    K: np.ndarray,
    dist_coeffs: Optional[Tuple[float, ...]],
    iters: int,
) -> Optional[np.ndarray]:
    lib = _load_lib()
    if lib is None:
        return None
    pts_arr = np.ascontiguousarray(pts, dtype=np.float64).reshape(-1, 2)
    n = len(pts_arr)
    if n == 0 or dist_coeffs is None:
        return pts_arr.copy()
    dc = (list(dist_coeffs) + [0.0] * 5)[:5]
    dist5 = np.array(dc, dtype=np.float64)
    out = np.empty((n, 2), dtype=np.float64)
    lib.vslam_undistort_points(
        _as_ptr_f64(pts_arr), int(n),
        float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]),
        _as_ptr_f64(dist5), int(iters), _as_ptr_f64(out),
    )
    return out


def parse_and_cull_buf_a_fast(
    data: bytes,
    max_features: int,
    scale_factor: float,
    source_label: str = "<buffer>",
    K: Optional[np.ndarray] = None,
    dist_coeffs: Optional[Tuple[float, ...]] = None,
    undistort_iters: int = 8,
) -> Optional[Tuple[Tuple[int, int, int, int, int, int, int, int, Tuple[int, ...]], List[Dict], np.ndarray]]:
    """Parse Buffer-A and optionally OctTree-cull + L0-scale + undistort in C++.

    Returns `(header_tuple, keypoints_list, descriptors_u8)` or `None` if C++ accel unavailable.
    """
    lib = _load_lib()
    if lib is None:
        return None

    raw_u8 = np.frombuffer(memoryview(data), dtype=np.uint8)
    n_bytes = len(raw_u8)
    if n_bytes < 64:
        raise ValueError(f"{source_label}: buffer smaller than 64-byte header ({n_bytes} B)")

    n_max_rec = (n_bytes - 64) // 40
    out_cap = min(max_features, n_max_rec) if max_features > 0 else n_max_rec
    out_cap = max(1, out_cap)

    hdr_u32 = np.zeros(7, dtype=np.uint32)
    ts_ns = np.zeros(1, dtype=np.uint64)
    lvl_counts = np.zeros(8, dtype=np.uint16)

    out_x = np.empty(out_cap, dtype=np.float64)
    out_y = np.empty(out_cap, dtype=np.float64)
    out_xl0 = np.empty(out_cap, dtype=np.float64)
    out_yl0 = np.empty(out_cap, dtype=np.float64)
    out_sc = np.empty(out_cap, dtype=np.float64)
    out_lvl = np.empty(out_cap, dtype=np.int32)
    out_val = np.empty(out_cap, dtype=np.int32)
    out_scr = np.empty(out_cap, dtype=np.int32)
    out_ang = np.empty(out_cap, dtype=np.int32)
    out_descs = np.empty((out_cap, 32), dtype=np.uint8)

    use_un = int(K is not None and dist_coeffs is not None and any(float(c) != 0.0 for c in dist_coeffs))
    dc = (list(dist_coeffs) + [0.0] * 5)[:5] if dist_coeffs is not None else [0.0] * 5
    dist5 = np.array(dc, dtype=np.float64)
    fx = float(K[0, 0]) if K is not None else 1.0
    fy = float(K[1, 1]) if K is not None else 1.0
    cx = float(K[0, 2]) if K is not None else 0.0
    cy = float(K[1, 2]) if K is not None else 0.0

    rc = lib.vslam_parse_and_cull_buf_a(
        _as_ptr_u8(raw_u8),
        int(n_bytes),
        int(max_features),
        float(scale_factor),
        use_un,
        fx,
        fy,
        cx,
        cy,
        _as_ptr_f64(dist5),
        int(undistort_iters),
        hdr_u32.ctypes.data_as(ctypes.POINTER(ctypes.c_uint32)),
        _as_ptr_u64(ts_ns),
        lvl_counts.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)),
        _as_ptr_f64(out_x),
        _as_ptr_f64(out_y),
        _as_ptr_f64(out_xl0),
        _as_ptr_f64(out_yl0),
        _as_ptr_f64(out_sc),
        _as_ptr_i32(out_lvl),
        _as_ptr_i32(out_val),
        _as_ptr_i32(out_scr),
        _as_ptr_i32(out_ang),
        _as_ptr_u8(out_descs),
        int(out_cap),
    )
    if rc < 0:
        if rc == -2:
            raise ValueError(f"{source_label}: bad Buffer-A magic")
        if rc == -3:
            raise ValueError(f"{source_label}: size {n_bytes} != expected {64 + int(hdr_u32[2]) * 40}")
        raise RuntimeError(f"{source_label}: vslam_parse_and_cull_buf_a failed ({rc})")

    n_kept = int(rc)
    hdr_tuple = (
        int(hdr_u32[0]),
        int(hdr_u32[1]),
        int(hdr_u32[2]),
        int(ts_ns[0]),
        int(hdr_u32[3]),
        int(hdr_u32[4]),
        int(hdr_u32[5]),
        int(hdr_u32[6]),
        tuple(int(v) for v in lvl_counts),
    )
    if n_kept == 0:
        return hdr_tuple, [], np.zeros((0, 32), dtype=np.uint8)

    xs = out_x[:n_kept].tolist()
    ys = out_y[:n_kept].tolist()
    xl0s = out_xl0[:n_kept].tolist()
    yl0s = out_yl0[:n_kept].tolist()
    scs = out_sc[:n_kept].tolist()
    lvls = out_lvl[:n_kept].tolist()
    vals = [bool(v) for v in out_val[:n_kept].tolist()]
    scrs = out_scr[:n_kept].tolist()
    angs = out_ang[:n_kept].tolist()
    ang_scale = _ANG_SCALE
    kps = [
        {
            "x": x,
            "y": y,
            "x_l0": xl0,
            "y_l0": yl0,
            "scale": sc,
            "level": lvl,
            "valid": val,
            "score": scr,
            "angle_u16": au16,
            "angle_deg": au16 * ang_scale,
        }
        for x, y, xl0, yl0, sc, lvl, val, scr, au16 in zip(
            xs, ys, xl0s, yl0s, scs, lvls, vals, scrs, angs
        )
    ]
    return hdr_tuple, kps, np.ascontiguousarray(out_descs[:n_kept])


def pack_matcher_job_stream_fast(
    train_kps_l0: List[Dict],
    train_descs: np.ndarray,
    query_kps_l0: List[Dict],
    query_descs: np.ndarray,
    width: int,
    height: int,
    ratio: float,
    win_r: float,
    th_dist: int,
    one_to_one: bool,
    check_orient: bool,
    use_window: bool,
    same_level_only: bool,
    grid_w: int,
    grid_h: int,
    pyr_levels: int,
) -> Optional[Dict]:
    lib = _load_lib()
    if lib is None:
        return None

    n_train = len(train_kps_l0)
    n_query = len(query_kps_l0)
    lim_len = 257

    t_x = np.array([kp["x_l0"] for kp in train_kps_l0], dtype=np.float64) if n_train else np.zeros(1, dtype=np.float64)
    t_y = np.array([kp["y_l0"] for kp in train_kps_l0], dtype=np.float64) if n_train else np.zeros(1, dtype=np.float64)
    t_a = np.array([kp["angle_u16"] for kp in train_kps_l0], dtype=np.int32) if n_train else np.zeros(1, dtype=np.int32)
    t_l = np.array([kp["level"] for kp in train_kps_l0], dtype=np.int32) if n_train else np.zeros(1, dtype=np.int32)
    t_d = np.ascontiguousarray(train_descs, dtype=np.uint8) if n_train else np.zeros((1, 32), dtype=np.uint8)

    q_x = np.array([kp["x_l0"] for kp in query_kps_l0], dtype=np.float64) if n_query else np.zeros(1, dtype=np.float64)
    q_y = np.array([kp["y_l0"] for kp in query_kps_l0], dtype=np.float64) if n_query else np.zeros(1, dtype=np.float64)
    q_a = np.array([kp["angle_u16"] for kp in query_kps_l0], dtype=np.int32) if n_query else np.zeros(1, dtype=np.int32)
    q_l = np.array([kp["level"] for kp in query_kps_l0], dtype=np.int32) if n_query else np.zeros(1, dtype=np.int32)
    q_d = np.ascontiguousarray(query_descs, dtype=np.uint8) if n_query else np.zeros((1, 32), dtype=np.uint8)

    stream = np.empty(lim_len + 5 * n_train + 6 * n_query, dtype=np.uint64)
    sorted_idx = np.empty(max(1, n_train), dtype=np.int32)
    train_meta = np.empty(max(1, n_train), dtype=np.uint64)
    q_m0 = np.empty(max(1, n_query), dtype=np.uint64)
    q_m1 = np.empty(max(1, n_query), dtype=np.uint64)
    train_descs_sorted = np.empty((max(1, n_train), 32), dtype=np.uint8)

    rc = lib.vslam_pack_matcher_job(
        _as_ptr_f64(t_x),
        _as_ptr_f64(t_y),
        _as_ptr_i32(t_a),
        _as_ptr_i32(t_l),
        _as_ptr_u8(t_d),
        int(n_train),
        _as_ptr_f64(q_x),
        _as_ptr_f64(q_y),
        _as_ptr_i32(q_a),
        _as_ptr_i32(q_l),
        _as_ptr_u8(q_d),
        int(n_query),
        int(width),
        int(height),
        int(grid_w),
        int(grid_h),
        ctypes.c_float(float(np.float32(ratio))),
        float(win_r),
        1 if same_level_only else 0,
        1 if use_window else 0,
        int(pyr_levels),
        _as_ptr_u64(stream),
        _as_ptr_i32(sorted_idx),
        _as_ptr_u64(train_meta),
        _as_ptr_u64(q_m0),
        _as_ptr_u64(q_m1),
        _as_ptr_u8(train_descs_sorted),
    )
    if rc == -2:
        raise ValueError("coordinate out of signed Q11.8 range")
    if rc == -3:
        raise ValueError(f"window radius {win_r} out of unsigned Q.8 20-bit range")
    if rc != 0:
        raise RuntimeError(f"vslam_pack_matcher_job failed ({rc})")

    return {
        "stream_u64": stream,
        "n_train": n_train,
        "n_query": n_query,
        "th_dist": int(th_dist),
        "one_to_one": bool(one_to_one),
        "check_orient": bool(check_orient),
        "ratio_lim": stream[:lim_len].astype(np.uint16),
        "train_meta_u64": train_meta[:n_train] if n_train else np.zeros(0, dtype=np.uint64),
        "query_meta0": q_m0[:n_query].tolist() if n_query else [],
        "query_meta1": q_m1[:n_query].tolist() if n_query else [],
        "sorted_train_indices": sorted_idx[:n_train].tolist() if n_train else [],
        "train_descs_sorted": train_descs_sorted[:n_train] if n_train else np.zeros((0, 32), dtype=np.uint8),
    }
