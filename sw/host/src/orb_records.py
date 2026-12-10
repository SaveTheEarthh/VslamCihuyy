#!/usr/bin/env python3
"""Binary codec for PL->PS Buffer-A records (fig2) and PS->PL Buffer-B matcher input (fig1)."""

from dataclasses import dataclass
from functools import lru_cache
import math
import os
import struct
import sys
from typing import Dict, List, Tuple

import numpy as np

_SRC_DIR = os.path.dirname(os.path.abspath(__file__))
_COMMON_MODEL = os.path.normpath(os.path.join(_SRC_DIR, "../../../common/model"))
_C_ACCEL_DIR = os.path.normpath(os.path.join(_SRC_DIR, "../c_accel"))
for _p in (_COMMON_MODEL, _C_ACCEL_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vslam_cfg import CFG
try:
    import ps_fast_accel as _ps_fast_accel
except ImportError:
    _ps_fast_accel = None

HEADER_MAGIC = CFG.MAGIC_ORBK
FMT_VERSION = CFG.FMT_VER
HEADER_SIZE = CFG.HEADER_BYTES
RECORD_SIZE = CFG.RECORD_BYTES
MAX_RECORDS = 1 << CFG.REC_AW
HEADER_STRUCT = struct.Struct("<8Q")
RECORD_META_STRUCT = struct.Struct("<Q")


def angle_u16_from_quad_sec(quad: int, sector: int, n_sect: int = CFG.N_SECT) -> int:
    """Convert (quadrant, sector) from orient_top to 16-bit binary angle (65536 = 360 deg)."""
    sec_bits = int(round(math.log2(max(4, n_sect) // 4)))
    sec_mask = (1 << sec_bits) - 1
    shift = 14 - sec_bits
    half = (1 << (shift - 1)) if shift > 0 else 0
    q = quad & 0x3
    s = sector & sec_mask
    if q == 1:
        bin_idx = (0 << sec_bits) | s
    elif q == 0:
        bin_idx = (1 << sec_bits) | ((~s) & sec_mask)
    elif q == 3:
        bin_idx = (2 << sec_bits) | s
    else:
        bin_idx = (3 << sec_bits) | ((~s) & sec_mask)
    return (bin_idx << shift) | half


def angle_deg_from_u16(angle_u16: int) -> float:
    return (float(angle_u16) * 360.0) / 65536.0


@dataclass
class FrameHeader:
    version: int
    frame_id: int
    n_records: int
    timestamp_ns: int
    width: int
    height: int
    n_dropped: int
    status: int
    level_counts: Tuple[int, ...]


@dataclass
class FramePacket:
    header: FrameHeader
    keypoints: List[Dict]
    descriptors: np.ndarray  # shape (N, 32), dtype uint8


def parse_frame_bytes(
    data: bytes,
    source_label: str = "<buffer>",
    include_desc_hex: bool = True,
    cull_max_features: int = 0,
) -> FramePacket:
    """Parse an in-memory Buffer-A byte buffer emitted by orb_record_writer.sv (DMA0 S2MM)."""
    if (
        cull_max_features > 0
        and not include_desc_hex
        and _ps_fast_accel is not None
        and _ps_fast_accel.is_available()
    ):
        fast_res = _ps_fast_accel.parse_and_cull_buf_a_fast(
            data,
            int(cull_max_features),
            float(CFG.PYR_SCALE_FACTOR),
            source_label=source_label,
        )
        if fast_res is not None:
            hdr_t, kps_fast, descs_fast = fast_res
            return FramePacket(
                header=FrameHeader(*hdr_t),
                keypoints=kps_fast,
                descriptors=descs_fast,
            )

    mv = memoryview(data)
    if len(mv) < HEADER_SIZE:
        raise ValueError(f"{source_label}: buffer smaller than {HEADER_SIZE}-byte header ({len(mv)} B)")

    h = HEADER_STRUCT.unpack_from(mv, 0)
    magic = h[0] & 0xFFFFFFFF
    version = (h[0] >> 32) & 0xFFFF
    if magic != HEADER_MAGIC:
        raise ValueError(f"{source_label}: bad magic 0x{magic:08x}, expected 0x{HEADER_MAGIC:08x}")

    frame_id = h[1] & 0xFFFFFFFF
    n_records = (h[1] >> 32) & 0xFFFFFFFF
    timestamp_ns = h[2]
    width = h[3] & 0xFFFF
    height = (h[3] >> 16) & 0xFFFF
    n_dropped = (h[3] >> 32) & 0xFFFF
    status = (h[3] >> 48) & 0xFFFF
    level_counts = (
        h[4] & 0xFFFF,
        (h[4] >> 16) & 0xFFFF,
        (h[4] >> 32) & 0xFFFF,
        (h[4] >> 48) & 0xFFFF,
        h[5] & 0xFFFF,
        (h[5] >> 16) & 0xFFFF,
        (h[5] >> 32) & 0xFFFF,
        (h[5] >> 48) & 0xFFFF,
    )

    expected_bytes = HEADER_SIZE + n_records * RECORD_SIZE
    if len(mv) != expected_bytes:
        raise ValueError(f"{source_label}: size {len(mv)} != expected {expected_bytes}")

    header = FrameHeader(
        version=version,
        frame_id=frame_id,
        n_records=n_records,
        timestamp_ns=timestamp_ns,
        width=width,
        height=height,
        n_dropped=n_dropped,
        status=status,
        level_counts=level_counts,
    )

    if n_records == 0:
        return FramePacket(header=header, keypoints=[], descriptors=np.zeros((0, 32), dtype=np.uint8))

    rec_u8 = np.frombuffer(mv, dtype=np.uint8, count=n_records * RECORD_SIZE, offset=HEADER_SIZE).reshape(
        n_records, RECORD_SIZE
    )
    descs = np.ascontiguousarray(rec_u8[:, :32])
    w4 = np.frombuffer(np.ascontiguousarray(rec_u8[:, 32:40]), dtype="<u8")

    xs = (w4 & np.uint64(0xFFF)).astype(np.float64).tolist()
    ys = ((w4 >> np.uint64(12)) & np.uint64(0xFFF)).astype(np.float64).tolist()
    lvls = ((w4 >> np.uint64(24)) & np.uint64(0x7)).astype(np.int64).tolist()
    valids = (((w4 >> np.uint64(27)) & np.uint64(0x1)) != 0).tolist()
    scores = ((w4 >> np.uint64(28)) & np.uint64(0xFFFF)).astype(np.int64).tolist()
    angles_u16 = ((w4 >> np.uint64(44)) & np.uint64(0xFFFF)).astype(np.int64).tolist()
    ang_scale = 360.0 / 65536.0

    if include_desc_hex:
        all_hex = np.ascontiguousarray(descs[:, ::-1]).tobytes().hex()
        keypoints = [
            {
                "x": x,
                "y": y,
                "level": lvl,
                "valid": val,
                "score": sc,
                "angle_u16": au16,
                "angle_deg": au16 * ang_scale,
                "desc_hex": all_hex[idx * 64 : (idx + 1) * 64],
            }
            for idx, (x, y, lvl, val, sc, au16) in enumerate(zip(xs, ys, lvls, valids, scores, angles_u16))
        ]
    else:
        keypoints = [
            {
                "x": x,
                "y": y,
                "level": lvl,
                "valid": val,
                "score": sc,
                "angle_u16": au16,
                "angle_deg": au16 * ang_scale,
            }
            for x, y, lvl, val, sc, au16 in zip(xs, ys, lvls, valids, scores, angles_u16)
        ]

    return FramePacket(header=header, keypoints=keypoints, descriptors=descs)


def parse_frame_bin(path: str) -> FramePacket:
    """Parse a Buffer-A binary file written by orb_record_writer.sv."""
    with open(path, "rb") as f:
        data = f.read()
    return parse_frame_bytes(data, source_label=path)


def serialize_frame_bytes(
    width: int,
    height: int,
    keypoints: List[Dict],
    descriptors: np.ndarray,
    frame_id: int = 0,
    timestamp_ns: int = 0,
    n_dropped: int = 0,
    status: int = 0,
) -> bytes:
    """Serialize keypoints and 256-bit descriptors into an in-memory PL Buffer-A byte blob."""
    n_records = len(keypoints)
    lvl_counts = [0] * 8
    for kp in keypoints:
        lvl_counts[int(kp["level"]) & 0x7] += 1

    h0 = HEADER_MAGIC | (FMT_VERSION << 32)
    h1 = (frame_id & 0xFFFFFFFF) | ((n_records & 0xFFFFFFFF) << 32)
    h2 = timestamp_ns & 0xFFFFFFFFFFFFFFFF
    h3 = (
        (width & 0xFFFF)
        | ((height & 0xFFFF) << 16)
        | ((n_dropped & 0xFFFF) << 32)
        | ((status & 0xFFFF) << 48)
    )
    h4 = (
        (lvl_counts[0] & 0xFFFF)
        | ((lvl_counts[1] & 0xFFFF) << 16)
        | ((lvl_counts[2] & 0xFFFF) << 32)
        | ((lvl_counts[3] & 0xFFFF) << 48)
    )
    h5 = (
        (lvl_counts[4] & 0xFFFF)
        | ((lvl_counts[5] & 0xFFFF) << 16)
        | ((lvl_counts[6] & 0xFFFF) << 32)
        | ((lvl_counts[7] & 0xFFFF) << 48)
    )

    chunks = [HEADER_STRUCT.pack(h0, h1, h2, h3, h4, h5, 0, 0)]
    for i, kp in enumerate(keypoints):
        if "angle_u16" in kp:
            ang_u16 = int(kp["angle_u16"]) & 0xFFFF
        else:
            ang_u16 = angle_u16_from_quad_sec(int(kp["quad"]), int(kp["sector"]))
        w4 = (
            (int(round(kp["x"])) & 0xFFF)
            | ((int(round(kp["y"])) & 0xFFF) << 12)
            | ((int(kp["level"]) & 0x3) << 24)
            | (1 << 27)
            | ((int(kp["score"]) & 0xFFF) << 28)
            | (ang_u16 << 44)
        )
        chunks.append(np.ascontiguousarray(descriptors[i], dtype=np.uint8).tobytes())
        chunks.append(RECORD_META_STRUCT.pack(w4))
    return b"".join(chunks)


def write_frame_bin(
    path: str,
    width: int,
    height: int,
    keypoints: List[Dict],
    descriptors: np.ndarray,
    frame_id: int = 0,
    timestamp_ns: int = 0,
) -> None:
    """Serialize keypoints and 256-bit descriptors into the PL Buffer-A binary file."""
    blob = serialize_frame_bytes(
        width, height, keypoints, descriptors, frame_id=frame_id, timestamp_ns=timestamp_ns
    )
    with open(path, "wb") as f:
        f.write(blob)


MATCH_COORD_FIELD_BITS = 20  # orb_match_pkg: x/y/r fields are 20 bits (signed Q11.8 for x/y)


@lru_cache(maxsize=32)
def _orb_ratio_table_cached(ratio_f32: float, lim_len: int) -> Tuple[int, ...]:
    r32 = np.float32(ratio_f32)
    lim = []
    for s in range(lim_len):
        n = 0
        thresh = np.float32(np.float32(s) * r32)
        while n <= 256 and (ratio_f32 <= 0.0 or np.float32(n) < thresh):
            n += 1
        lim.append(n)
    return tuple(lim)


def orb_ratio_table(ratio: float) -> np.ndarray:
    """ratio_lim[257] in float32, bit-exact mirror of orb_ratio_table() in hw/matcher/hls/orb_match.h."""
    return np.array(_orb_ratio_table_cached(float(np.float32(ratio)), int(CFG.MATCH_LIM_LEN)), dtype=np.uint16)


def _check_coord_budget(int_bits: int, frac_bits: int) -> None:
    if 1 + int_bits + frac_bits > MATCH_COORD_FIELD_BITS:
        raise ValueError(
            f"Buffer-B coord Q{int_bits}.{frac_bits} needs {1 + int_bits + frac_bits} bits "
            f"(signed) > {MATCH_COORD_FIELD_BITS}-bit orb_match_top field"
        )


def _pack_signed_q(val: float, int_bits: int, frac_bits: int) -> int:
    """Signed Qm.n -> 20-bit two's complement field; raises ValueError on overflow (no silent wrap)."""
    _check_coord_budget(int_bits, frac_bits)
    q = int(round(float(val) * (1 << frac_bits)))
    lim = 1 << (MATCH_COORD_FIELD_BITS - 1)
    if not (-lim <= q < lim):
        raise ValueError(f"coordinate {val} out of signed Q{int_bits}.{frac_bits} range")
    return q & ((1 << MATCH_COORD_FIELD_BITS) - 1)


def pack_train_meta_q11_8(
    x: float, y: float, angle_u16: int, level: int, valid: bool = True,
    coord_int_bits: int = CFG.BUF_B_COORD_INT_BITS, coord_frac_bits: int = CFG.BUF_B_COORD_FRAC_BITS,
) -> int:
    """Train meta u64: [19:0] x [39:20] y [55:40] angle16 [58:56] level [63] valid."""
    return (
        _pack_signed_q(x, coord_int_bits, coord_frac_bits)
        | (_pack_signed_q(y, coord_int_bits, coord_frac_bits) << 20)
        | ((int(angle_u16) & 0xFFFF) << 40)
        | ((int(level) & 0x7) << 56)
        | ((1 if valid else 0) << 63)
    )


def pack_query_meta_q11_8(
    x: float, y: float, r: float, angle_u16: int, lo: int, hi: int, min_lvl: int, max_lvl: int,
    use_window: bool = True, valid: bool = True,
    coord_int_bits: int = CFG.BUF_B_COORD_INT_BITS, coord_frac_bits: int = CFG.BUF_B_COORD_FRAC_BITS,
) -> Tuple[int, int]:
    """Query meta (m0, m1). m0: [19:0] x [39:20] y [59:40] r. m1: [15:0] ang [31:16] lo [47:32] hi
    [50:48] min_lvl [53:51] max_lvl [62] use_win [63] valid."""
    rq = int(round(float(r) * (1 << coord_frac_bits)))
    if not (0 <= rq < (1 << MATCH_COORD_FIELD_BITS)):
        raise ValueError(f"window radius {r} out of unsigned Q.{coord_frac_bits} 20-bit range")
    m0 = (
        _pack_signed_q(x, coord_int_bits, coord_frac_bits)
        | (_pack_signed_q(y, coord_int_bits, coord_frac_bits) << 20)
        | (rq << 40)
    )
    m1 = (
        (int(angle_u16) & 0xFFFF)
        | ((int(lo) & 0xFFFF) << 16)
        | ((int(hi) & 0xFFFF) << 32)
        | ((int(min_lvl) & 0x7) << 48)
        | ((int(max_lvl) & 0x7) << 51)
        | ((1 if use_window else 0) << 62)
        | ((1 if valid else 0) << 63)
    )
    return m0, m1


def pack_matcher_buffer_b(
    keypoints_l0: List[Dict],
    descriptors: np.ndarray,
    width: int,
    height: int,
    ratio: float = CFG.MATCH_RATIO,
    grid_w: int = CFG.BUF_B_GRID_W,
    grid_h: int = CFG.BUF_B_GRID_H,
    coord_int_bits: int = CFG.BUF_B_COORD_INT_BITS,
    coord_frac_bits: int = CFG.BUF_B_COORD_FRAC_BITS,
) -> Dict:
    """Pack train features (grid-cell sorted) as PL orb_match_top 40-byte train records (signed Q11.8)."""
    _check_coord_budget(coord_int_bits, coord_frac_bits)

    indexed = []
    for idx, kp in enumerate(keypoints_l0):
        cx = min(grid_w - 1, max(0, int(kp["x_l0"] * grid_w / max(1, width))))
        cy = min(grid_h - 1, max(0, int(kp["y_l0"] * grid_h / max(1, height))))
        indexed.append((cx, cy, idx, kp))
    indexed.sort(key=lambda item: (item[0], item[1], item[2]))

    buf = bytearray()
    sorted_indices: List[int] = []
    train_meta: List[int] = []
    cell_ranges: Dict[Tuple[int, int], Tuple[int, int]] = {}
    for pos, (cx, cy, orig_idx, kp) in enumerate(indexed):
        meta = pack_train_meta_q11_8(
            kp["x_l0"], kp["y_l0"], kp["angle_u16"], kp["level"], True,
            coord_int_bits, coord_frac_bits,
        )
        buf.extend(np.ascontiguousarray(descriptors[orig_idx], dtype=np.uint8).tobytes())
        buf.extend(RECORD_META_STRUCT.pack(meta))
        sorted_indices.append(orig_idx)
        train_meta.append(meta)
        lo, _ = cell_ranges.get((cx, cy), (pos, pos))
        cell_ranges[(cx, cy)] = (lo, pos + 1)

    return {
        "train_bytes": bytes(buf),
        "train_meta_u64": np.array(train_meta, dtype=np.uint64),
        "sorted_indices": sorted_indices,
        "ratio_lim": orb_ratio_table(ratio),
        "grid_dims": (grid_w, grid_h),
        "cell_ranges": cell_ranges,
    }


def pack_matcher_job_stream(
    train_kps_l0: List[Dict],
    train_descs: np.ndarray,
    query_kps_l0: List[Dict],
    query_descs: np.ndarray,
    width: int,
    height: int,
    ratio: float = CFG.MATCH_INIT_RATIO,
    win_r: float = CFG.MATCH_WIN_R,
    th_dist: int = CFG.MATCH_TH_DIST,
    one_to_one: bool = bool(CFG.MATCH_ONE_TO_ONE),
    check_orient: bool = bool(CFG.MATCH_CHECK_ORIENT),
    use_window: bool = True,
    same_level_only: bool = True,
    grid_w: int = CFG.BUF_B_GRID_W,
    grid_h: int = CFG.BUF_B_GRID_H,
    coord_int_bits: int = CFG.BUF_B_COORD_INT_BITS,
    coord_frac_bits: int = CFG.BUF_B_COORD_FRAC_BITS,
) -> Dict:
    """Build the full orb_match_top DMA1 stream: ratio_lim[257] + 5*n_train + 6*n_query u64 words.

    Output index of orb_match_top refers to the SORTED train order (sorted_train_indices maps back).
    """
    if (
        _ps_fast_accel is not None
        and coord_int_bits == 11
        and coord_frac_bits == 8
        and int(CFG.MATCH_LIM_LEN) == 257
        and _ps_fast_accel.is_available()
    ):
        fast_job = _ps_fast_accel.pack_matcher_job_stream_fast(
            train_kps_l0,
            train_descs,
            query_kps_l0,
            query_descs,
            width,
            height,
            ratio,
            win_r,
            th_dist,
            one_to_one,
            check_orient,
            use_window,
            same_level_only,
            grid_w,
            grid_h,
            int(CFG.PYR_LEVELS),
        )
        if fast_job is not None:
            return fast_job

    buf_b = pack_matcher_buffer_b(
        train_kps_l0, train_descs, width, height, ratio, grid_w, grid_h, coord_int_bits, coord_frac_bits,
    )
    n_train = len(train_kps_l0)
    n_query = len(query_kps_l0)
    lim_len = int(CFG.MATCH_LIM_LEN)
    stream = np.empty(lim_len + 5 * n_train + 6 * n_query, dtype="<u8")
    stream[:lim_len] = buf_b["ratio_lim"]

    if n_train > 0:
        sorted_idx = np.asarray(buf_b["sorted_indices"], dtype=np.intp)
        train_desc_sorted = np.ascontiguousarray(train_descs[sorted_idx], dtype=np.uint8)
        t_blk = stream[lim_len : lim_len + 5 * n_train].reshape(n_train, 5)
        t_blk[:, :4] = train_desc_sorted.view("<u8")
        t_blk[:, 4] = buf_b["train_meta_u64"]
    else:
        train_desc_sorted = np.zeros((0, 32), dtype=np.uint8)

    q_m0: List[int] = []
    q_m1: List[int] = []
    if n_query > 0:
        min_lvl_default = 0
        max_lvl_default = int(CFG.PYR_LEVELS) - 1
        for kp in query_kps_l0:
            lvl = int(kp["level"])
            min_lvl, max_lvl = (lvl, lvl) if same_level_only else (min_lvl_default, max_lvl_default)
            m0, m1 = pack_query_meta_q11_8(
                kp["x_l0"], kp["y_l0"], win_r, kp["angle_u16"], 0, n_train, min_lvl, max_lvl,
                use_window, True, coord_int_bits, coord_frac_bits,
            )
            q_m0.append(m0)
            q_m1.append(m1)
        q_desc_c = np.ascontiguousarray(query_descs, dtype=np.uint8)
        q_blk = stream[lim_len + 5 * n_train :].reshape(n_query, 6)
        q_blk[:, :4] = q_desc_c.view("<u8")
        q_blk[:, 4] = np.asarray(q_m0, dtype=np.uint64)
        q_blk[:, 5] = np.asarray(q_m1, dtype=np.uint64)

    return {
        "stream_u64": stream.astype(np.uint64, copy=False),
        "n_train": n_train,
        "n_query": n_query,
        "th_dist": int(th_dist),
        "one_to_one": bool(one_to_one),
        "check_orient": bool(check_orient),
        "ratio_lim": buf_b["ratio_lim"],
        "train_meta_u64": buf_b["train_meta_u64"],
        "query_meta0": q_m0,
        "query_meta1": q_m1,
        "sorted_train_indices": buf_b["sorted_indices"],
        "train_descs_sorted": train_desc_sorted,
    }


def unpack_matcher_output(raw_words) -> List[Tuple[int, int]]:
    """Decode orb_match_top m_axis u32 words -> (train_idx or -1, hamming_dist) per query."""
    out: List[Tuple[int, int]] = []
    for w in raw_words:
        w = int(w)
        raw_idx = w & 0xFFFF
        out.append((-1 if raw_idx == 0xFFFF else raw_idx, (w >> 16) & 0xFFFF))
    return out
