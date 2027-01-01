#!/usr/bin/env python3
"""Reversibly patch upstream UZ-SLAMLab/ORB_SLAM3 to add KR260 FPGA & Option 1+ PS hooks.

Runtime switches on the compiled ORB-SLAM3 binaries:
  VSLAM_USE_FPGA=0   -> unmodified CPU ORB-SLAM3 (with Tier 1 + Option 1+ PS optimizations)
  VSLAM_USE_FPGA=1   -> FPGA DMA0 extractor + DMA1 init matcher (via FpgaVslamDriver)

Usage:
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --check
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py
  python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --ps-only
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


def _replace_once(src: str, target: str, repl: str, label: str, path: Path) -> str:
    n = src.count(target)
    if n != 1:
        raise RuntimeError(f"Anchor '{label}' matched {n} times (expected 1) in {path}")
    return src.replace(target, repl, 1)


def _patch_orb_matcher(mat_path: Path, check_only: bool, ps_only: bool = False) -> Tuple[str, str]:
    txt = mat_path.read_text(encoding="utf-8")
    need_fpga = (not ps_only) and (_MARKER not in txt)
    need_popcnt = "KR260_POPCNT_HOOK_BEGIN" not in txt
    need_opt1p = "KR260_OPT1P_ORBMATCHER_BEGIN" not in txt
    if not (need_fpga or need_popcnt or need_opt1p):
        return "already_patched", str(mat_path)

    inc_anchor = re.search(r'(#include\s+"ORBmatcher\.h"[^\n]*\n)', txt)
    fn_pat = re.compile(
        r"(int\s+ORBmatcher::SearchForInitialization\s*\([^\)]*\)\s*\{)",
        re.MULTILINE | re.DOTALL,
    )
    m_fn = fn_pat.search(txt)
    dist_pat = re.compile(
        r"(int\s+ORBmatcher::DescriptorDistance\s*\(\s*const\s+cv::Mat\s*&\s*a\s*,\s*const\s+cv::Mat\s*&\s*b\s*\)\s*\{)(.*?)(\n    \})",
        re.MULTILINE | re.DOTALL,
    )
    m_dist = dist_pat.search(txt)
    if not (inc_anchor and m_dist and (not need_fpga or m_fn)):
        raise RuntimeError(f"Could not locate ORBmatcher anchors in {mat_path}")

    opt_anchors = [
        (
            "mp_left_desc",
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();",
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();\n"
            "                    const unsigned char* mpDescPtr = MPdescriptor.ptr<unsigned char>();",
        ),
        (
            "mp_left_dist",
            "                        const cv::Mat &d = F.mDescriptors.row(idx);\n\n"
            "                        const int dist = DescriptorDistance(MPdescriptor,d);",
            "                        const int dist = kr260DescriptorDistanceRaw(mpDescPtr, F.mDescriptors.ptr<unsigned char>(static_cast<int>(idx)));",
        ),
        (
            "mp_right_desc",
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();\n\n"
            "                    int bestDist=256;\n"
            "                    int bestLevel= -1;\n"
            "                    int bestDist2=256;\n"
            "                    int bestLevel2 = -1;\n"
            "                    int bestIdx =-1 ;\n\n"
            "                    // Get best and second matches with near keypoints\n"
            "                    for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)\n"
            "                    {\n"
            "                        const size_t idx = *vit;\n\n"
            "                        if(F.mvpMapPoints[idx + F.Nleft])",
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();\n"
            "                    const unsigned char* mpDescPtr = MPdescriptor.ptr<unsigned char>();\n\n"
            "                    int bestDist=256;\n"
            "                    int bestLevel= -1;\n"
            "                    int bestDist2=256;\n"
            "                    int bestLevel2 = -1;\n"
            "                    int bestIdx =-1 ;\n\n"
            "                    // Get best and second matches with near keypoints\n"
            "                    for(vector<size_t>::const_iterator vit=vIndices.begin(), vend=vIndices.end(); vit!=vend; vit++)\n"
            "                    {\n"
            "                        const size_t idx = *vit;\n\n"
            "                        if(F.mvpMapPoints[idx + F.Nleft])",
        ),
        (
            "mp_right_dist",
            "                        const cv::Mat &d = F.mDescriptors.row(idx + F.Nleft);\n\n"
            "                        const int dist = DescriptorDistance(MPdescriptor,d);",
            "                        const int dist = kr260DescriptorDistanceRaw(mpDescPtr, F.mDescriptors.ptr<unsigned char>(static_cast<int>(idx + F.Nleft)));",
        ),
        (
            "mm_rothist",
            "        vector<int> rotHist[HISTO_LENGTH];\n"
            "        for(int i=0;i<HISTO_LENGTH;i++)\n"
            "            rotHist[i].reserve(500);\n"
            "        const float factor = 1.0f/HISTO_LENGTH;\n\n"
            "        const Sophus::SE3f Tcw = CurrentFrame.GetPose();",
            "        vector<int> rotHist[HISTO_LENGTH];\n"
            "        for(int i=0;i<HISTO_LENGTH;i++)\n"
            "            rotHist[i].reserve(64);\n"
            "        const float factor = 1.0f/HISTO_LENGTH;\n\n"
            "        const Sophus::SE3f Tcw = CurrentFrame.GetPose();",
        ),
        (
            "mm_left_desc",
            "                    else\n"
            "                        vIndices2 = CurrentFrame.GetFeaturesInArea(uv(0),uv(1), radius, nLastOctave-1, nLastOctave+1);\n\n"
            "                    if(vIndices2.empty())\n"
            "                        continue;\n\n"
            "                    const cv::Mat dMP = pMP->GetDescriptor();\n\n"
            "                    int bestDist = 256;\n"
            "                    int bestIdx2 = -1;",
            "                    else\n"
            "                        vIndices2 = CurrentFrame.GetFeaturesInArea(uv(0),uv(1), radius, nLastOctave-1, nLastOctave+1);\n\n"
            "                    if(vIndices2.empty())\n"
            "                        continue;\n\n"
            "                    const cv::Mat dMP = pMP->GetDescriptor();\n"
            "                    const unsigned char* mpDescPtr = dMP.ptr<unsigned char>();\n\n"
            "                    int bestDist = 256;\n"
            "                    int bestIdx2 = -1;",
        ),
        (
            "mm_left_dist",
            "                            if(er>radius)\n"
            "                                continue;\n"
            "                        }\n\n"
            "                        const cv::Mat &d = CurrentFrame.mDescriptors.row(i2);\n\n"
            "                        const int dist = DescriptorDistance(dMP,d);",
            "                            if(er>radius)\n"
            "                                continue;\n"
            "                        }\n\n"
            "                        const int dist = kr260DescriptorDistanceRaw(mpDescPtr, CurrentFrame.mDescriptors.ptr<unsigned char>(static_cast<int>(i2)));",
        ),
        (
            "mm_right_desc",
            "                        const cv::Mat dMP = pMP->GetDescriptor();\n\n"
            "                        int bestDist = 256;\n"
            "                        int bestIdx2 = -1;",
            "                        const cv::Mat dMP = pMP->GetDescriptor();\n"
            "                        const unsigned char* mpDescPtr = dMP.ptr<unsigned char>();\n\n"
            "                        int bestDist = 256;\n"
            "                        int bestIdx2 = -1;",
        ),
        (
            "mm_right_dist",
            "                            const cv::Mat &d = CurrentFrame.mDescriptors.row(i2 + CurrentFrame.Nleft);\n\n"
            "                            const int dist = DescriptorDistance(dMP,d);",
            "                            const int dist = kr260DescriptorDistanceRaw(mpDescPtr, CurrentFrame.mDescriptors.ptr<unsigned char>(static_cast<int>(i2 + CurrentFrame.Nleft)));",
        ),
    ]
    if need_opt1p:
        # Validate anchors on current text (handle mp_left_desc matching twice: left and right)
        if txt.count("                    const cv::Mat MPdescriptor = pMP->GetDescriptor();") != 2:
            raise RuntimeError(f"Expected 2 MPdescriptor lines in {mat_path}")
        for label, target, _ in opt_anchors[1:]:
            if txt.count(target) != 1:
                raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {mat_path}")

    if check_only:
        return "ready", str(mat_path)

    _backup_once(mat_path)
    if need_fpga:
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

    if need_opt1p or need_popcnt:
        inc_anchor = re.search(r'(#include\s+"ORBmatcher\.h"[^\n]*\n)', txt)
        assert inc_anchor is not None
        if "KR260_OPT1P_ORBMATCHER_BEGIN" not in txt:
            raw_hdr = (
                "// KR260_OPT1P_ORBMATCHER_BEGIN\n"
                "#include <cstdint>\n"
                "#include <cstring>\n"
                "namespace {\n"
                "inline int kr260DescriptorDistanceRaw(const unsigned char* pa, const unsigned char* pb) {\n"
                "    int dist = 0;\n"
                "    for (int i = 0; i < 4; ++i) {\n"
                "        uint64_t va = 0, vb = 0;\n"
                "        std::memcpy(&va, pa + i * 8, 8);\n"
                "        std::memcpy(&vb, pb + i * 8, 8);\n"
                "        dist += __builtin_popcountll(va ^ vb);\n"
                "    }\n"
                "    return dist;\n"
                "}\n"
                "}\n"
                "// KR260_OPT1P_ORBMATCHER_END\n"
            )
            txt = txt[: inc_anchor.end()] + raw_hdr + txt[inc_anchor.end() :]

    if need_popcnt:
        m_dist = dist_pat.search(txt)
        assert m_dist is not None
        popcnt_body = """
        // KR260_POPCNT_HOOK_BEGIN
        return kr260DescriptorDistanceRaw(a.ptr<unsigned char>(), b.ptr<unsigned char>());
        // KR260_POPCNT_HOOK_END"""
        txt = txt[: m_dist.end(1)] + popcnt_body + txt[m_dist.start(3) :]

    if need_opt1p:
        # Apply mp_right_desc before mp_left_desc so both MPdescriptor sites stay uniquely anchored
        mp_right_target = opt_anchors[2][1]
        mp_right_repl = opt_anchors[2][2]
        txt = _replace_once(txt, mp_right_target, mp_right_repl, "mp_right_desc", mat_path)
        mp_left_unique_target = (
            "                if(!vIndices.empty()){\n"
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();"
        )
        mp_left_unique_repl = (
            "                if(!vIndices.empty()){\n"
            "                    const cv::Mat MPdescriptor = pMP->GetDescriptor();\n"
            "                    const unsigned char* mpDescPtr = MPdescriptor.ptr<unsigned char>();"
        )
        txt = _replace_once(txt, mp_left_unique_target, mp_left_unique_repl, "mp_left_desc", mat_path)
        for idx in (1, 3, 4, 5, 6, 7, 8):
            label, target, repl = opt_anchors[idx]
            txt = _replace_once(txt, target, repl, label, mat_path)

    mat_path.write_text(txt, encoding="utf-8")
    return "patched", str(mat_path)


def _patch_map_point_h(path: Path, check_only: bool) -> Tuple[str, str]:
    txt = path.read_text(encoding="utf-8")
    if "KR260_OPT1P_MAPPOINT_H_BEGIN" in txt:
        return "already_patched", str(path)

    replacements = [
        (
            "mp_h_inc",
            "#include <mutex>\n",
            "#include <mutex>\n"
            "// KR260_OPT1P_MAPPOINT_H_BEGIN\n"
            "#include <atomic>\n"
            "#include <unordered_map>\n"
            "// KR260_OPT1P_MAPPOINT_H_END\n",
        ),
        (
            "mp_h_ser_bad",
            "        ar & mbBad;\n",
            "        bool bBad = mbBad.load(std::memory_order_relaxed);\n"
            "        ar & bBad;\n"
            "        mbBad.store(bBad, std::memory_order_relaxed);\n",
        ),
        (
            "mp_h_methods",
            "    bool isBad();\n",
            "    inline bool isBad() { return mbBad.load(std::memory_order_acquire); }\n"
            "    void GetFrustumData(Eigen::Vector3f &pos, Eigen::Vector3f &normal, float &minDist, float &maxDist);\n"
            "    void VoteKeyFrames(std::unordered_map<KeyFrame*, int> &kfCounter);\n",
        ),
        (
            "mp_h_field_bad",
            "     bool mbBad;\n",
            "     std::atomic<bool> mbBad;\n",
        ),
    ]
    for label, target, _ in replacements:
        if txt.count(target) != 1:
            raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {path}")
    if check_only:
        return "ready", str(path)

    _backup_once(path)
    for label, target, repl in replacements:
        txt = _replace_once(txt, target, repl, label, path)
    path.write_text(txt, encoding="utf-8")
    return "patched", str(path)


def _patch_map_point_cc(path: Path, check_only: bool) -> Tuple[str, str]:
    txt = path.read_text(encoding="utf-8")
    if "KR260_OPT1P_MAPPOINT_CC_BEGIN" in txt:
        return "already_patched", str(path)

    bad_store_target = "        mbBad=true;\n"
    is_bad_target = (
        "bool MapPoint::isBad()\n"
        "{\n"
        "    unique_lock<mutex> lock1(mMutexFeatures,std::defer_lock);\n"
        "    unique_lock<mutex> lock2(mMutexPos,std::defer_lock);\n"
        "    lock(lock1, lock2);\n"
        "\n"
        "    return mbBad;\n"
        "}\n"
    )
    get_desc_target = (
        "cv::Mat MapPoint::GetDescriptor()\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexFeatures);\n"
        "    return mDescriptor.clone();\n"
        "}\n"
    )
    if txt.count(bad_store_target) != 2:
        raise RuntimeError(f"Expected 2 'mbBad=true;' sites in {path}, found {txt.count(bad_store_target)}")
    if txt.count(is_bad_target) != 1:
        raise RuntimeError(f"Expected 1 MapPoint::isBad() body in {path}, found {txt.count(is_bad_target)}")
    if txt.count(get_desc_target) != 1:
        raise RuntimeError(f"Expected 1 MapPoint::GetDescriptor() body in {path}, found {txt.count(get_desc_target)}")

    if check_only:
        return "ready", str(path)

    _backup_once(path)
    txt = txt.replace(bad_store_target, "        mbBad.store(true, std::memory_order_release);\n")
    is_bad_repl = (
        "// KR260_OPT1P_MAPPOINT_CC_BEGIN\n"
        "#if 0\n"
        + is_bad_target
        + "#endif\n"
        "void MapPoint::GetFrustumData(Eigen::Vector3f &pos, Eigen::Vector3f &normal, float &minDist, float &maxDist)\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexPos);\n"
        "    pos = mWorldPos;\n"
        "    normal = mNormalVector;\n"
        "    minDist = mfMinDistance;\n"
        "    maxDist = mfMaxDistance;\n"
        "}\n"
        "\n"
        "void MapPoint::VoteKeyFrames(std::unordered_map<KeyFrame*, int> &kfCounter)\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexFeatures);\n"
        "    for(auto it = mObservations.begin(), itend = mObservations.end(); it != itend; ++it)\n"
        "        kfCounter[it->first]++;\n"
        "}\n"
        "// KR260_OPT1P_MAPPOINT_CC_END\n"
    )
    txt = _replace_once(txt, is_bad_target, is_bad_repl, "mp_cc_isbad", path)
    get_desc_repl = (
        "cv::Mat MapPoint::GetDescriptor()\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexFeatures);\n"
        "    return mDescriptor;\n"
        "}\n"
    )
    txt = _replace_once(txt, get_desc_target, get_desc_repl, "mp_cc_getdesc", path)
    path.write_text(txt, encoding="utf-8")
    return "patched", str(path)


def _patch_key_frame_h(path: Path, check_only: bool) -> Tuple[str, str]:
    txt = path.read_text(encoding="utf-8")
    if "KR260_OPT1P_KEYFRAME_H_BEGIN" in txt:
        return "already_patched", str(path)

    replacements = [
        (
            "kf_h_inc",
            "#include <mutex>\n",
            "#include <mutex>\n"
            "// KR260_OPT1P_KEYFRAME_H_BEGIN\n"
            "#include <atomic>\n"
            "// KR260_OPT1P_KEYFRAME_H_END\n",
        ),
        (
            "kf_h_ser_bad",
            "        ar & mbBad;\n",
            "        bool bBad = mbBad.load(std::memory_order_relaxed);\n"
            "        ar & bBad;\n"
            "        mbBad.store(bBad, std::memory_order_relaxed);\n",
        ),
        (
            "kf_h_copy_mpm",
            "    std::vector<MapPoint*> GetMapPointMatches();\n",
            "    std::vector<MapPoint*> GetMapPointMatches();\n"
            "    void CopyMapPointMatches(std::vector<MapPoint*> &out);\n",
        ),
        (
            "kf_h_isbad",
            "    bool isBad();\n",
            "    inline bool isBad() { return mbBad.load(std::memory_order_acquire); }\n",
        ),
        (
            "kf_h_field_bad",
            "    bool mbBad;    \n",
            "    std::atomic<bool> mbBad;\n",
        ),
    ]
    for label, target, _ in replacements:
        if txt.count(target) != 1:
            raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {path}")
    if check_only:
        return "ready", str(path)

    _backup_once(path)
    for label, target, repl in replacements:
        txt = _replace_once(txt, target, repl, label, path)
    path.write_text(txt, encoding="utf-8")
    return "patched", str(path)


def _patch_key_frame_cc(path: Path, check_only: bool) -> Tuple[str, str]:
    txt = path.read_text(encoding="utf-8")
    if "KR260_OPT1P_KEYFRAME_CC_BEGIN" in txt:
        return "already_patched", str(path)

    get_mpm_target = (
        "vector<MapPoint*> KeyFrame::GetMapPointMatches()\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexFeatures);\n"
        "    return mvpMapPoints;\n"
        "}\n"
    )
    bad_store_target = "        mbBad = true;\n"
    is_bad_target = (
        "bool KeyFrame::isBad()\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexConnections);\n"
        "    return mbBad;\n"
        "}\n"
    )
    for label, target in [
        ("kf_cc_get_mpm", get_mpm_target),
        ("kf_cc_bad_store", bad_store_target),
        ("kf_cc_isbad", is_bad_target),
    ]:
        if txt.count(target) != 1:
            raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {path}")
    if check_only:
        return "ready", str(path)

    _backup_once(path)
    get_mpm_repl = (
        get_mpm_target
        + "\n// KR260_OPT1P_KEYFRAME_CC_BEGIN\n"
        "void KeyFrame::CopyMapPointMatches(std::vector<MapPoint*> &out)\n"
        "{\n"
        "    unique_lock<mutex> lock(mMutexFeatures);\n"
        "    out.assign(mvpMapPoints.begin(), mvpMapPoints.end());\n"
        "}\n"
        "// KR260_OPT1P_KEYFRAME_CC_END\n"
    )
    txt = _replace_once(txt, get_mpm_target, get_mpm_repl, "kf_cc_get_mpm", path)
    txt = _replace_once(txt, bad_store_target, "        mbBad.store(true, std::memory_order_release);\n", "kf_cc_bad_store", path)
    txt = _replace_once(txt, is_bad_target, "#if 0\n" + is_bad_target + "#endif\n", "kf_cc_isbad", path)
    path.write_text(txt, encoding="utf-8")
    return "patched", str(path)


def _patch_tracking(tracking_path: Path, check_only: bool) -> Tuple[str, str]:
    txt = tracking_path.read_text(encoding="utf-8")
    need_viewer = "KR260_VIEWER_GUARD_BEGIN" not in txt
    need_opt1p = "KR260_OPT1P_TRACKING_BEGIN" not in txt
    if not (need_viewer or need_opt1p):
        return "already_patched", str(tracking_path)

    viewer_anchor = (
        "        // Update drawer\n"
        "        mpFrameDrawer->Update(this);\n"
        "        if(mCurrentFrame.isSet())\n"
        "            mpMapDrawer->SetCurrentCameraPose(mCurrentFrame.GetPose());"
    )
    if need_viewer and txt.count(viewer_anchor) != 1:
        raise RuntimeError(f"Could not locate unique Tracking drawer update anchor in {tracking_path}")

    opt_replacements = [
        (
            "trk_inc",
            '#include "Tracking.h"\n',
            '#include "Tracking.h"\n'
            "// KR260_OPT1P_TRACKING_BEGIN\n"
            "#include <algorithm>\n"
            "#include <unordered_map>\n"
            "// KR260_OPT1P_TRACKING_END\n",
        ),
        (
            "trk_set_ref",
            "void Tracking::UpdateLocalMap()\n"
            "{\n"
            "    // This is for visualization\n"
            "    mpAtlas->SetReferenceMapPoints(mvpLocalMapPoints);",
            "void Tracking::UpdateLocalMap()\n"
            "{\n"
            "    // This is for visualization\n"
            "    if(mpViewer)\n"
            "        mpAtlas->SetReferenceMapPoints(mvpLocalMapPoints);",
        ),
        (
            "trk_upd_pts",
            "        KeyFrame* pKF = *itKF;\n"
            "        const vector<MapPoint*> vpMPs = pKF->GetMapPointMatches();\n"
            "\n"
            "        for(vector<MapPoint*>::const_iterator itMP=vpMPs.begin(), itEndMP=vpMPs.end(); itMP!=itEndMP; itMP++)\n"
            "        {\n"
            "\n"
            "            MapPoint* pMP = *itMP;\n"
            "            if(!pMP)\n"
            "                continue;\n"
            "            if(pMP->mnTrackReferenceForFrame==mCurrentFrame.mnId)\n"
            "                continue;\n"
            "            if(!pMP->isBad())\n"
            "            {\n"
            "                count_pts++;\n"
            "                mvpLocalMapPoints.push_back(pMP);\n"
            "                pMP->mnTrackReferenceForFrame=mCurrentFrame.mnId;\n"
            "            }\n"
            "        }",
            "        KeyFrame* pKF = *itKF;\n"
            "        static vector<MapPoint*> vpMPs;\n"
            "        pKF->CopyMapPointMatches(vpMPs);\n"
            "        const size_t nMPs = vpMPs.size();\n"
            "\n"
            "        for(size_t k=0; k<nMPs; k++)\n"
            "        {\n"
            "            if(k + 4 < nMPs && vpMPs[k + 4])\n"
            "                __builtin_prefetch(vpMPs[k + 4], 0, 1);\n"
            "            MapPoint* pMP = vpMPs[k];\n"
            "            if(!pMP)\n"
            "                continue;\n"
            "            if(pMP->mnTrackReferenceForFrame==mCurrentFrame.mnId)\n"
            "                continue;\n"
            "            pMP->mnTrackReferenceForFrame=mCurrentFrame.mnId;\n"
            "            if(!pMP->isBad())\n"
            "            {\n"
            "                count_pts++;\n"
            "                mvpLocalMapPoints.push_back(pMP);\n"
            "            }\n"
            "        }",
        ),
        (
            "trk_upd_kf",
            "    map<KeyFrame*,int> keyframeCounter;\n"
            "    if(!mpAtlas->isImuInitialized() || (mCurrentFrame.mnId<mnLastRelocFrameId+2))\n"
            "    {\n"
            "        for(int i=0; i<mCurrentFrame.N; i++)\n"
            "        {\n"
            "            MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];\n"
            "            if(pMP)\n"
            "            {\n"
            "                if(!pMP->isBad())\n"
            "                {\n"
            "                    const map<KeyFrame*,tuple<int,int>> observations = pMP->GetObservations();\n"
            "                    for(map<KeyFrame*,tuple<int,int>>::const_iterator it=observations.begin(), itend=observations.end(); it!=itend; it++)\n"
            "                        keyframeCounter[it->first]++;\n"
            "                }\n"
            "                else\n"
            "                {\n"
            "                    mCurrentFrame.mvpMapPoints[i]=NULL;\n"
            "                }\n"
            "            }\n"
            "        }\n"
            "    }\n"
            "    else\n"
            "    {\n"
            "        for(int i=0; i<mLastFrame.N; i++)\n"
            "        {\n"
            "            // Using lastframe since current frame has not matches yet\n"
            "            if(mLastFrame.mvpMapPoints[i])\n"
            "            {\n"
            "                MapPoint* pMP = mLastFrame.mvpMapPoints[i];\n"
            "                if(!pMP)\n"
            "                    continue;\n"
            "                if(!pMP->isBad())\n"
            "                {\n"
            "                    const map<KeyFrame*,tuple<int,int>> observations = pMP->GetObservations();\n"
            "                    for(map<KeyFrame*,tuple<int,int>>::const_iterator it=observations.begin(), itend=observations.end(); it!=itend; it++)\n"
            "                        keyframeCounter[it->first]++;\n"
            "                }\n"
            "                else\n"
            "                {\n"
            "                    // MODIFICATION\n"
            "                    mLastFrame.mvpMapPoints[i]=NULL;\n"
            "                }\n"
            "            }\n"
            "        }\n"
            "    }\n"
            "\n"
            "\n"
            "    int max=0;\n"
            "    KeyFrame* pKFmax= static_cast<KeyFrame*>(NULL);\n"
            "\n"
            "    mvpLocalKeyFrames.clear();\n"
            "    mvpLocalKeyFrames.reserve(3*keyframeCounter.size());\n"
            "\n"
            "    // All keyframes that observe a map point are included in the local map. Also check which keyframe shares most points\n"
            "    for(map<KeyFrame*,int>::const_iterator it=keyframeCounter.begin(), itEnd=keyframeCounter.end(); it!=itEnd; it++)\n"
            "    {\n"
            "        KeyFrame* pKF = it->first;\n"
            "\n"
            "        if(pKF->isBad())\n"
            "            continue;\n"
            "\n"
            "        if(it->second>max)\n"
            "        {\n"
            "            max=it->second;\n"
            "            pKFmax=pKF;\n"
            "        }\n"
            "\n"
            "        mvpLocalKeyFrames.push_back(pKF);\n"
            "        pKF->mnTrackReferenceForFrame = mCurrentFrame.mnId;\n"
            "    }",
            "    std::unordered_map<KeyFrame*,int> keyframeCounter;\n"
            "    keyframeCounter.reserve(128);\n"
            "    if(!mpAtlas->isImuInitialized() || (mCurrentFrame.mnId<mnLastRelocFrameId+2))\n"
            "    {\n"
            "        for(int i=0; i<mCurrentFrame.N; i++)\n"
            "        {\n"
            "            MapPoint* pMP = mCurrentFrame.mvpMapPoints[i];\n"
            "            if(pMP)\n"
            "            {\n"
            "                if(!pMP->isBad())\n"
            "                {\n"
            "                    pMP->VoteKeyFrames(keyframeCounter);\n"
            "                }\n"
            "                else\n"
            "                {\n"
            "                    mCurrentFrame.mvpMapPoints[i]=NULL;\n"
            "                }\n"
            "            }\n"
            "        }\n"
            "    }\n"
            "    else\n"
            "    {\n"
            "        for(int i=0; i<mLastFrame.N; i++)\n"
            "        {\n"
            "            // Using lastframe since current frame has not matches yet\n"
            "            if(mLastFrame.mvpMapPoints[i])\n"
            "            {\n"
            "                MapPoint* pMP = mLastFrame.mvpMapPoints[i];\n"
            "                if(!pMP)\n"
            "                    continue;\n"
            "                if(!pMP->isBad())\n"
            "                {\n"
            "                    pMP->VoteKeyFrames(keyframeCounter);\n"
            "                }\n"
            "                else\n"
            "                {\n"
            "                    // MODIFICATION\n"
            "                    mLastFrame.mvpMapPoints[i]=NULL;\n"
            "                }\n"
            "            }\n"
            "        }\n"
            "    }\n"
            "\n"
            "\n"
            "    int max=0;\n"
            "    KeyFrame* pKFmax= static_cast<KeyFrame*>(NULL);\n"
            "\n"
            "    static std::vector<std::pair<KeyFrame*,int>> kfVotes;\n"
            "    kfVotes.clear();\n"
            "    kfVotes.reserve(keyframeCounter.size());\n"
            "    for(auto it=keyframeCounter.begin(), itEnd=keyframeCounter.end(); it!=itEnd; ++it)\n"
            "        kfVotes.emplace_back(it->first, it->second);\n"
            "    std::sort(kfVotes.begin(), kfVotes.end(),\n"
            "              [](const std::pair<KeyFrame*,int>& a, const std::pair<KeyFrame*,int>& b){ return a.first < b.first; });\n"
            "\n"
            "    mvpLocalKeyFrames.clear();\n"
            "    mvpLocalKeyFrames.reserve(3*kfVotes.size());\n"
            "\n"
            "    // All keyframes that observe a map point are included in the local map. Also check which keyframe shares most points\n"
            "    for(const auto& kv : kfVotes)\n"
            "    {\n"
            "        KeyFrame* pKF = kv.first;\n"
            "\n"
            "        if(pKF->isBad())\n"
            "            continue;\n"
            "\n"
            "        if(kv.second>max)\n"
            "        {\n"
            "            max=kv.second;\n"
            "            pKFmax=pKF;\n"
            "        }\n"
            "\n"
            "        mvpLocalKeyFrames.push_back(pKF);\n"
            "        pKF->mnTrackReferenceForFrame = mCurrentFrame.mnId;\n"
            "    }",
        ),
        (
            "trk_slp",
            "    // Project points in frame and check its visibility\n"
            "    for(vector<MapPoint*>::iterator vit=mvpLocalMapPoints.begin(), vend=mvpLocalMapPoints.end(); vit!=vend; vit++)\n"
            "    {\n"
            "        MapPoint* pMP = *vit;\n"
            "\n"
            "        if(pMP->mnLastFrameSeen == mCurrentFrame.mnId)\n"
            "            continue;\n"
            "        if(pMP->isBad())\n"
            "            continue;\n"
            "        // Project (this fills MapPoint variables for matching)\n"
            "        if(mCurrentFrame.isInFrustum(pMP,0.5))\n"
            "        {\n"
            "            pMP->IncreaseVisible();\n"
            "            nToMatch++;\n"
            "        }\n"
            "        if(pMP->mbTrackInView)\n"
            "        {\n"
            "            mCurrentFrame.mmProjectPoints[pMP->mnId] = cv::Point2f(pMP->mTrackProjX, pMP->mTrackProjY);\n"
            "        }\n"
            "    }",
            "    // Project points in frame and check its visibility\n"
            "    const size_t nLMP = mvpLocalMapPoints.size();\n"
            "    for(size_t k=0; k<nLMP; k++)\n"
            "    {\n"
            "        if(k + 4 < nLMP)\n"
            "            __builtin_prefetch(mvpLocalMapPoints[k + 4], 0, 1);\n"
            "        MapPoint* pMP = mvpLocalMapPoints[k];\n"
            "\n"
            "        if(pMP->mnLastFrameSeen == mCurrentFrame.mnId)\n"
            "            continue;\n"
            "        if(pMP->isBad())\n"
            "            continue;\n"
            "        // Project (this fills MapPoint variables for matching)\n"
            "        if(mCurrentFrame.isInFrustum(pMP,0.5))\n"
            "        {\n"
            "            pMP->IncreaseVisible();\n"
            "            nToMatch++;\n"
            "        }\n"
            "        if(mpViewer && pMP->mbTrackInView)\n"
            "        {\n"
            "            mCurrentFrame.mmProjectPoints[pMP->mnId] = cv::Point2f(pMP->mTrackProjX, pMP->mTrackProjY);\n"
            "        }\n"
            "    }",
        ),
    ]
    if need_opt1p:
        for label, target, _ in opt_replacements:
            if txt.count(target) != 1:
                raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {tracking_path}")

    if check_only:
        return "ready", str(tracking_path)

    _backup_once(tracking_path)
    if need_viewer:
        repl = (
            "        // KR260_VIEWER_GUARD_BEGIN\n"
            "        if(mpViewer) {\n"
            "            // Update drawer\n"
            "            mpFrameDrawer->Update(this);\n"
            "            if(mCurrentFrame.isSet())\n"
            "                mpMapDrawer->SetCurrentCameraPose(mCurrentFrame.GetPose());\n"
            "        }\n"
            "        // KR260_VIEWER_GUARD_END"
        )
        txt = _replace_once(txt, viewer_anchor, repl, "viewer_guard", tracking_path)
    if need_opt1p:
        for label, target, repl in opt_replacements:
            txt = _replace_once(txt, target, repl, label, tracking_path)

    tracking_path.write_text(txt, encoding="utf-8")
    return "patched", str(tracking_path)


def _patch_frame(frame_path: Path, check_only: bool) -> Tuple[str, str]:
    txt = frame_path.read_text(encoding="utf-8")
    if "KR260_OPT1P_FRAME_BEGIN" in txt:
        return "already_patched", str(frame_path)

    replacements = [
        (
            "fr_copy_mk",
            "mK_(Converter::toMatrix3f(frame.mK))",
            "mK_(frame.mK_)",
        ),
        (
            "fr_frustum",
            "        // 3D in absolute coordinates\n"
            "        Eigen::Matrix<float,3,1> P = pMP->GetWorldPos();\n"
            "\n"
            "        // 3D in camera coordinates\n"
            "        const Eigen::Matrix<float,3,1> Pc = mRcw * P + mtcw;\n"
            "        const float Pc_dist = Pc.norm();\n"
            "\n"
            "        // Check positive depth\n"
            "        const float &PcZ = Pc(2);\n"
            "        const float invz = 1.0f/PcZ;\n"
            "        if(PcZ<0.0f)\n"
            "            return false;\n"
            "\n"
            "        const Eigen::Vector2f uv = mpCamera->project(Pc);\n"
            "\n"
            "        if(uv(0)<mnMinX || uv(0)>mnMaxX)\n"
            "            return false;\n"
            "        if(uv(1)<mnMinY || uv(1)>mnMaxY)\n"
            "            return false;\n"
            "\n"
            "        pMP->mTrackProjX = uv(0);\n"
            "        pMP->mTrackProjY = uv(1);\n"
            "\n"
            "        // Check distance is in the scale invariance region of the MapPoint\n"
            "        const float maxDistance = pMP->GetMaxDistanceInvariance();\n"
            "        const float minDistance = pMP->GetMinDistanceInvariance();\n"
            "        const Eigen::Vector3f PO = P - mOw;\n"
            "        const float dist = PO.norm();\n"
            "\n"
            "        if(dist<minDistance || dist>maxDistance)\n"
            "            return false;\n"
            "\n"
            "        // Check viewing angle\n"
            "        Eigen::Vector3f Pn = pMP->GetNormal();\n"
            "\n"
            "        const float viewCos = PO.dot(Pn)/dist;\n"
            "\n"
            "        if(viewCos<viewingCosLimit)\n"
            "            return false;\n"
            "\n"
            "        // Predict scale in the image\n"
            "        const int nPredictedLevel = pMP->PredictScale(dist,this);\n"
            "\n"
            "        // Data used by the tracking\n"
            "        pMP->mbTrackInView = true;\n"
            "        pMP->mTrackProjX = uv(0);\n"
            "        pMP->mTrackProjXR = uv(0) - mbf*invz;\n"
            "\n"
            "        pMP->mTrackDepth = Pc_dist;\n",
            "        // KR260_OPT1P_FRAME_BEGIN\n"
            "        Eigen::Vector3f P, Pn;\n"
            "        float rawMinDist = 0.0f, rawMaxDist = 0.0f;\n"
            "        pMP->GetFrustumData(P, Pn, rawMinDist, rawMaxDist);\n"
            "\n"
            "        // 3D in camera coordinates\n"
            "        const Eigen::Matrix<float,3,1> Pc = mRcw * P + mtcw;\n"
            "\n"
            "        // Check positive depth\n"
            "        const float &PcZ = Pc(2);\n"
            "        if(PcZ<0.0f)\n"
            "            return false;\n"
            "        const float invz = 1.0f/PcZ;\n"
            "\n"
            "        const Eigen::Vector2f uv = mpCamera->project(Pc);\n"
            "\n"
            "        if(uv(0)<mnMinX || uv(0)>mnMaxX)\n"
            "            return false;\n"
            "        if(uv(1)<mnMinY || uv(1)>mnMaxY)\n"
            "            return false;\n"
            "\n"
            "        pMP->mTrackProjX = uv(0);\n"
            "        pMP->mTrackProjY = uv(1);\n"
            "\n"
            "        // Check distance is in the scale invariance region of the MapPoint\n"
            "        const float maxDistance = 1.2f * rawMaxDist;\n"
            "        const float minDistance = 0.8f * rawMinDist;\n"
            "        const Eigen::Vector3f PO = P - mOw;\n"
            "        const float dist = PO.norm();\n"
            "\n"
            "        if(dist<minDistance || dist>maxDistance)\n"
            "            return false;\n"
            "\n"
            "        // Check viewing angle\n"
            "        const float viewCos = PO.dot(Pn)/dist;\n"
            "\n"
            "        if(viewCos<viewingCosLimit)\n"
            "            return false;\n"
            "\n"
            "        // Predict scale in the image\n"
            "        int nPredictedLevel = static_cast<int>(ceil(log(rawMaxDist/dist)/mfLogScaleFactor));\n"
            "        if(nPredictedLevel<0)\n"
            "            nPredictedLevel = 0;\n"
            "        else if(nPredictedLevel>=mnScaleLevels)\n"
            "            nPredictedLevel = mnScaleLevels-1;\n"
            "\n"
            "        // Data used by the tracking\n"
            "        pMP->mbTrackInView = true;\n"
            "        pMP->mTrackProjX = uv(0);\n"
            "        pMP->mTrackProjXR = uv(0) - mbf*invz;\n"
            "\n"
            "        pMP->mTrackDepth = Pc.norm();\n"
            "        // KR260_OPT1P_FRAME_END\n",
        ),
        (
            "fr_area_reserve",
            "    vector<size_t> vIndices;\n"
            "    vIndices.reserve(N);",
            "    vector<size_t> vIndices;\n"
            "    vIndices.reserve(64);",
        ),
        (
            "fr_area_vcell",
            "            const vector<size_t> vCell = (!bRight) ? mGrid[ix][iy] : mGridRight[ix][iy];",
            "            const vector<size_t> &vCell = (!bRight) ? mGrid[ix][iy] : mGridRight[ix][iy];",
        ),
    ]
    for label, target, _ in replacements:
        if txt.count(target) != 1:
            raise RuntimeError(f"Anchor '{label}' matched {txt.count(target)} times (expected 1) in {frame_path}")
    if check_only:
        return "ready", str(frame_path)

    _backup_once(frame_path)
    for label, target, repl in replacements:
        txt = _replace_once(txt, target, repl, label, frame_path)
    frame_path.write_text(txt, encoding="utf-8")
    return "patched", str(frame_path)


def main() -> int:
    ap = argparse.ArgumentParser(description="Apply or revert reversible KR260 FPGA & Option 1+ PS hooks in ORB_SLAM3")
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
    ap.add_argument("--ps-only", action="store_true", help="Apply/check only PS optimization hooks (skip CMake/ORBextractor/DMA1)")
    ap.add_argument("--revert", action="store_true", help="Restore .orig backup files")
    args = ap.parse_args()

    orb_dir = Path(args.orbslam3_dir).resolve()
    vslam_dir = Path(args.vslam_dir).resolve()
    all_targets = [
        orb_dir / "CMakeLists.txt",
        orb_dir / "src" / "ORBextractor.cc",
        orb_dir / "include" / "MapPoint.h",
        orb_dir / "src" / "MapPoint.cc",
        orb_dir / "include" / "KeyFrame.h",
        orb_dir / "src" / "KeyFrame.cc",
        orb_dir / "src" / "ORBmatcher.cc",
        orb_dir / "src" / "Tracking.cc",
        orb_dir / "src" / "Frame.cc",
    ]
    targets = all_targets[2:] if args.ps_only else all_targets
    for p in targets:
        if not p.is_file():
            raise FileNotFoundError(f"Expected ORB_SLAM3 file missing: {p}")

    if args.revert:
        for p in targets:
            restored = _restore_orig(p)
            print(f"[REVERT] {p}: {'restored .orig' if restored else 'no .orig backup'}")
        return 0

    results = []
    if not args.ps_only:
        results.append(_patch_cmake(all_targets[0], vslam_dir, args.check))
        results.append(_patch_orb_extractor(all_targets[1], args.check))
    results.extend([
        _patch_map_point_h(all_targets[2], args.check),
        _patch_map_point_cc(all_targets[3], args.check),
        _patch_key_frame_h(all_targets[4], args.check),
        _patch_key_frame_cc(all_targets[5], args.check),
        _patch_orb_matcher(all_targets[6], args.check, ps_only=args.ps_only),
        _patch_tracking(all_targets[7], args.check),
        _patch_frame(all_targets[8], args.check),
    ])
    for status, path in results:
        print(f"[{status.upper()}] {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
