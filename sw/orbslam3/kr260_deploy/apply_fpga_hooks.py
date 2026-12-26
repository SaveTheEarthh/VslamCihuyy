#!/usr/bin/env python3
"""Reversibly patch upstream UZ-SLAMLab/ORB_SLAM3 to add KR260 FPGA hooks.

Runtime switches on the compiled ORB-SLAM3 binaries:
  VSLAM_USE_FPGA=0   -> unmodified CPU ORB-SLAM3
  VSLAM_USE_FPGA=1   -> FPGA DMA0 extractor + DMA1 init matcher (via FpgaVslamDriver)

Usage:
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --check
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --revert
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
from pathlib import Path
from typing import Tuple

_MARKER = "// KR260_FPGA_HOOK_BEGIN"

_CMAKE_MARKER = "# KR260_FPGA_CMAKE_BEGIN"


def _default_vslam_dir() -> Path:
    return Path(__file__).resolve().parent.parent


def _backup_once(path: Path) -> None:
    orig = Path(str(path) + ".orig")
    if not orig.exists():
        shutil.copy2(path, orig)


def _restore_orig(path: Path) -> bool:
    orig = Path(str(path) + ".orig")
    if orig.exists():
        shutil.copy2(orig, path)
        orig.unlink()
        return True
    return False


def _patch_cmake(cmake_path: Path, vslam_dir: Path, check_only: bool) -> Tuple[str, str]:
    txt = cmake_path.read_text(encoding="utf-8")
    if _CMAKE_MARKER in txt:
        return "already_patched", str(cmake_path)

    m_incl = re.search(r"(include_directories\([^\)]*\))", txt)
    if not m_incl:
        m_incl = re.search(r"(\nadd_library\s*\()", txt)
    m_lib = re.search(r"(add_library\s*\(\s*\$\{PROJECT_NAME\}[^\)]*\))", txt)
    m_link = re.search(r"(target_link_libraries\s*\(\s*\$\{PROJECT_NAME\}[^\)]*\))", txt)
    if not (m_incl and m_lib and m_link):
        raise RuntimeError(f"Could not locate expected CMake anchors in {cmake_path}")

    if check_only:
        return "ready", str(cmake_path)

    _backup_once(cmake_path)
    hook_block = (
        f"\n{_CMAKE_MARKER}\n"
        f"add_definitions(-DUSE_KR260_FPGA -DHAVE_OPENCV)\n"
        f"include_directories(\"{vslam_dir.as_posix()}\")\n"
        f"# KR260_FPGA_CMAKE_END\n"
    )
    txt = txt[: m_incl.end()] + hook_block + txt[m_incl.end() :]

    # Re-locate anchors after first insertion
    m_lib = re.search(r"(add_library\s*\(\s*\$\{PROJECT_NAME\}[^\)]*)\)", txt)
    assert m_lib is not None
    txt = (
        txt[: m_lib.end(1)]
        + f"\n  \"{vslam_dir.as_posix()}/fpga_vslam_driver.cpp\""
        + txt[m_lib.end(1) :]
    )

    m_link = re.search(r"(target_link_libraries\s*\(\s*\$\{PROJECT_NAME\}[^\)]*)\)", txt)
    assert m_link is not None
    txt = txt[: m_link.end(1)] + "\n  dl" + txt[m_link.end(1) :]

    cmake_path.write_text(txt, encoding="utf-8")
    return "patched", str(cmake_path)


def _patch_orb_extractor(ext_path: Path, check_only: bool) -> Tuple[str, str]:
    txt = ext_path.read_text(encoding="utf-8")
    if _MARKER in txt:
        return "already_patched", str(ext_path)

    inc_anchor = re.search(r'(#include\s+"ORBextractor\.h"[^\n]*\n)', txt)
    fn_pat = re.compile(
        r"(int\s+ORBextractor::operator\(\)\s*\([^\)]*\)\s*\{)",
        re.MULTILINE | re.DOTALL,
    )
    m_fn = fn_pat.search(txt)
    if not (inc_anchor and m_fn):
        raise RuntimeError(f"Could not locate ORBextractor::operator() anchor in {ext_path}")

    if check_only:
        return "ready", str(ext_path)

    _backup_once(ext_path)
    inc_block = (
        f"{_MARKER}\n"
        '#include "orbslam3_bridge.hpp"\n'
        '#include "fpga_orbslam3_runtime.hpp"\n'
        '#include <chrono>\n'
        "// KR260_FPGA_HOOK_END\n"
    )
    txt = txt[: inc_anchor.end()] + inc_block + txt[inc_anchor.end() :]

    m_fn = fn_pat.search(txt)
    assert m_fn is not None
    hook_body = f"""
{_MARKER}
#ifdef USE_KR260_FPGA
    if (vslam_ps::isFpgaExtractEnabled() && !_image.empty() && _mask.empty() && vLappingArea.size() >= 2 && vLappingArea[0] == 0 && (vLappingArea[1] == 0 || vLappingArea[1] >= _image.size().width)) {{
        cv::Mat img_mat = _image.getMat();
        auto& drv = vslam_ps::getGlobalFpgaDriver();
        if (img_mat.cols == static_cast<int>(drv.imgWidth()) && img_mat.rows == static_cast<int>(drv.imgHeight())) {{
            cv::Mat fpga_descs;
            vslam_ps::ExtractStats est;
            const auto& rt_flags = vslam_ps::getFpgaRuntimeFlags();
            const uint8_t ini_thr = static_cast<uint8_t>(iniThFAST);
            const uint8_t eff_min_thr =
                (minThFAST < iniThFAST && minThFAST > 0) ? static_cast<uint8_t>(minThFAST) : rt_flags.adaptive_min_thr;
            vslam_ps::AdaptiveFastController* af_ptr =
                rt_flags.adaptive_thr ? &vslam_ps::getGlobalAdaptiveFast() : nullptr;
            const int n_kept = vslam_ps::fpgaExtractToOrbSlam3(
                drv,
                img_mat,
                vslam_ps::nextFpgaFrameId(),
                static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()),
                nfeatures,
                _keypoints,
                fpga_descs,
                ini_thr,
                false,
                &est,
                af_ptr,
                eff_min_thr,
                rt_flags.adaptive_max_thr,
                rt_flags.tile_cfg,
                rt_flags.harris_rescore);
            if (fpga_descs.empty()) {{
                _descriptors.release();
            }} else {{
                _descriptors.create(fpga_descs.rows, fpga_descs.cols, fpga_descs.type());
                fpga_descs.copyTo(_descriptors.getMat());
            }}
            vslam_ps::getGlobalFpgaTelemetry().recordExtract(est.elapsed_ms, n_kept, est);
            if (af_ptr != nullptr) {{
                vslam_ps::getGlobalFpgaTelemetry().recordAdaptiveState(
                    af_ptr->retries(), af_ptr->currentThr());
            }}
            return (vLappingArea[1] >= img_mat.cols) ? 0 : n_kept;
        }}
    }}
#endif
// KR260_FPGA_HOOK_END
"""
    txt = txt[: m_fn.end()] + hook_body + txt[m_fn.end() :]
    ext_path.write_text(txt, encoding="utf-8")
    return "patched", str(ext_path)


def _patch_orb_matcher(mat_path: Path, check_only: bool) -> Tuple[str, str]:
    txt = mat_path.read_text(encoding="utf-8")
    if _MARKER in txt:
        return "already_patched", str(mat_path)

    inc_anchor = re.search(r'(#include\s+"ORBmatcher\.h"[^\n]*\n)', txt)
    fn_pat = re.compile(
        r"(int\s+ORBmatcher::SearchForInitialization\s*\([^\)]*\)\s*\{)",
        re.MULTILINE | re.DOTALL,
    )
    m_fn = fn_pat.search(txt)
    if not (inc_anchor and m_fn):
        raise RuntimeError(f"Could not locate ORBmatcher::SearchForInitialization anchor in {mat_path}")

    if check_only:
        return "ready", str(mat_path)

    _backup_once(mat_path)
    inc_block = (
        f"{_MARKER}\n"
        '#include "orbslam3_bridge.hpp"\n'
        '#include "fpga_orbslam3_runtime.hpp"\n'
        "// KR260_FPGA_HOOK_END\n"
    )
    txt = txt[: inc_anchor.end()] + inc_block + txt[inc_anchor.end() :]

    m_fn = fn_pat.search(txt)
    assert m_fn is not None
    hook_body = f"""
{_MARKER}
#ifdef USE_KR260_FPGA
    if (vslam_ps::isFpgaMatchEnabled()) {{
        std::vector<std::pair<int32_t, int32_t>> f2_cells(static_cast<size_t>(std::max(0, F2.N)), {{-1, -1}});
        for (int ix = 0; ix < FRAME_GRID_COLS; ++ix) {{
            for (int iy = 0; iy < FRAME_GRID_ROWS; ++iy) {{
                for (size_t j : F2.mGrid[ix][iy]) {{
                    if (j < f2_cells.size()) {{
                        f2_cells[j] = {{ix, iy}};
                    }}
                }}
            }}
        }}
        vslam_ps::MatchStats mst;
        const int nm = vslam_ps::fpgaMatchSearchForInit(
            vslam_ps::getGlobalFpgaDriver(),
            F1.mvKeysUn,
            F1.mDescriptors,
            F2.mvKeysUn,
            F2.mDescriptors,
            f2_cells,
            vbPrevMatched,
            vnMatches12,
            windowSize,
            mfNNratio,
            mbCheckOrientation,
            Frame::mnMinX,
            Frame::mnMinY,
            Frame::mfGridElementWidthInv,
            Frame::mfGridElementHeightInv,
            FRAME_GRID_COLS,
            FRAME_GRID_ROWS,
            &mst);
        if (nm >= 0) {{
            vslam_ps::getGlobalFpgaTelemetry().recordMatch(mst.elapsed_ms, nm);
            return nm;
        }}
    }}
#endif
// KR260_FPGA_HOOK_END
"""
    txt = txt[: m_fn.end()] + hook_body + txt[m_fn.end() :]
    mat_path.write_text(txt, encoding="utf-8")
    return "patched", str(mat_path)


def main() -> int:
    ap = argparse.ArgumentParser(description="Apply or revert reversible KR260 FPGA hooks in ORB_SLAM3")
    ap.add_argument(
        "--orbslam3-dir",
        default=os.path.expanduser("~/vslam_ws/ORB_SLAM3"),
        help="Path to ORB_SLAM3 checkout (default: ~/vslam_ws/ORB_SLAM3)",
    )
    ap.add_argument(
        "--vslam-dir",
        default=str(_default_vslam_dir()),
        help="Path to VslamCihuyy/sw/orbslam3 directory",
    )
    ap.add_argument("--check", action="store_true", help="Check hook anchors without editing files")
    ap.add_argument("--revert", action="store_true", help="Restore .orig backup files")
    args = ap.parse_args()

    orb_dir = Path(args.orbslam3_dir).resolve()
    vslam_dir = Path(args.vslam_dir).resolve()
    targets = [
        orb_dir / "CMakeLists.txt",
        orb_dir / "src" / "ORBextractor.cc",
        orb_dir / "src" / "ORBmatcher.cc",
    ]
    for p in targets:
        if not p.is_file():
            raise FileNotFoundError(f"Expected ORB_SLAM3 file missing: {p}")

    if args.revert:
        for p in targets:
            restored = _restore_orig(p)
            print(f"[REVERT] {p}: {'restored .orig' if restored else 'no .orig backup'}")
        return 0

    results = [
        _patch_cmake(targets[0], vslam_dir, args.check),
        _patch_orb_extractor(targets[1], args.check),
        _patch_orb_matcher(targets[2], args.check),
    ]
    for status, path in results:
        print(f"[{status.upper()}] {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
