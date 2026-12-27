// Live USB UVC Webcam Stage 2 runner (ORB-SLAM3 + Kria KR260 FPGA) with 3D MapPoint .ply export.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/videoio/videoio.hpp>

#include "System.h"
#include "fpga_orbslam3_runtime.hpp"

namespace {

volatile sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

struct MapPtEntry {
    float x, y, z;
    uint8_t r, g, b;
    uint32_t obs;
};

struct PoseEntry {
    double ts;
    float tx, ty, tz;
    float qx, qy, qz, qw;
};

// Overloads support both ORB-SLAM3 v1.0 (Eigen::Vector3f) and v0.4 (cv::Mat) GetWorldPos().
inline bool extractXYZ(const Eigen::Vector3f& p, float& x, float& y, float& z) {
    x = p.x();
    y = p.y();
    z = p.z();
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

inline bool extractXYZ(const cv::Mat& p, float& x, float& y, float& z) {
    if (p.empty() || p.total() < 3) return false;
    if (p.type() == CV_32F) {
        x = p.at<float>(0);
        y = p.at<float>(1);
        z = p.at<float>(2);
    } else if (p.type() == CV_64F) {
        x = static_cast<float>(p.at<double>(0));
        y = static_cast<float>(p.at<double>(1));
        z = static_cast<float>(p.at<double>(2));
    } else {
        return false;
    }
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

bool ensureDir(const std::string& path) {
    struct stat st {};
    if (stat(path.c_str(), &st) == 0) return S_ISDIR(st.st_mode);
    const size_t pos = path.find_last_of('/');
    if (pos != std::string::npos && pos > 0) {
        if (!ensureDir(path.substr(0, pos))) return false;
    }
    return mkdir(path.c_str(), 0755) == 0 || (stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode));
}

bool checkFpgaLoadedIfEnabled() {
    if (!vslam_ps::isFpgaExtractEnabled() && !vslam_ps::isFpgaMatchEnabled()) return true;
    const auto pl_cfg = vslam_pl::FpgaDriverConfig::fromEnv();
    if (!pl_cfg.pl_lib_path.empty() || pl_cfg.pl_backend == "cuda" || pl_cfg.pl_backend == "cpu") {
        std::cout << "[MONO_LIVE_KR260] Using PL plugin backend ("
                  << (!pl_cfg.pl_lib_path.empty() ? pl_cfg.pl_lib_path : pl_cfg.pl_backend)
                  << ") — skipping fpga0 bitstream check.\n";
        return true;
    }
    std::ifstream ifs("/sys/class/fpga_manager/fpga0/state");
    std::string state;
    if (!ifs.is_open() || !std::getline(ifs, state)) {
        std::cerr << "[ERROR] FPGA mode enabled (VSLAM_USE_FPGA*) but cannot read /sys/class/fpga_manager/fpga0/state.\n"
                  << "        Load bitstream first via load_bitstream_pynq.py to avoid AXI bus freeze.\n";
        return false;
    }
    if (state.rfind("operating", 0) != 0) {
        std::cerr << "[ERROR] FPGA mode enabled (VSLAM_USE_FPGA*) but fpga0 state is '" << state << "' (expected 'operating').\n"
                  << "        Run load_bitstream_pynq.py vslam.bit first!\n";
        return false;
    }
    return true;
}

cv::Mat fitTo640x480(const cv::Mat& bgr) {
    const int tw = 640, th = 480;
    if (bgr.cols == tw && bgr.rows == th) return bgr;
    cv::Mat cropped = bgr;
    const double target_ar = static_cast<double>(tw) / static_cast<double>(th);
    const double src_ar = static_cast<double>(bgr.cols) / static_cast<double>(std::max(1, bgr.rows));
    if (std::abs(src_ar - target_ar) > 0.01 * target_ar) {
        if (src_ar > target_ar) {
            const int nw = std::max(1, static_cast<int>(std::llround(bgr.rows * target_ar)));
            const int x0 = std::max(0, (bgr.cols - nw) / 2);
            cropped = bgr(cv::Rect(x0, 0, nw, bgr.rows));
        } else {
            const int nh = std::max(1, static_cast<int>(std::llround(bgr.cols / target_ar)));
            const int y0 = std::max(0, (bgr.rows - nh) / 2);
            cropped = bgr(cv::Rect(0, y0, bgr.cols, nh));
        }
    }
    cv::Mat out;
    cv::resize(cropped, out, cv::Size(tw, th), 0, 0, cv::INTER_AREA);
    return out;
}

void writePly(const std::string& path, const std::unordered_map<unsigned long, MapPtEntry>& pts) {
    std::vector<const MapPtEntry*> valid;
    valid.reserve(pts.size());
    for (const auto& kv : pts) {
        const MapPtEntry& e = kv.second;
        if (std::isfinite(e.x) && std::isfinite(e.y) && std::isfinite(e.z)) valid.push_back(&e);
    }
    std::ofstream ofs(path);
    ofs << "ply\nformat ascii 1.0\n"
        << "element vertex " << valid.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        << "end_header\n";
    ofs << std::fixed << std::setprecision(6);
    for (const MapPtEntry* e : valid) {
        ofs << e->x << " " << e->y << " " << e->z << " "
            << static_cast<int>(e->r) << " " << static_cast<int>(e->g) << " " << static_cast<int>(e->b) << "\n";
    }
}

void writeTumTraj(const std::string& path, const std::vector<PoseEntry>& poses) {
    std::ofstream ofs(path);
    ofs << "# timestamp tx ty tz qx qy qz qw\n";
    ofs << std::fixed << std::setprecision(6);
    for (const auto& p : poses) {
        ofs << p.ts << " " << p.tx << " " << p.ty << " " << p.tz << " "
            << p.qx << " " << p.qy << " " << p.qz << " " << p.qw << "\n";
    }
}

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " --voc <ORBvoc.txt> --yaml <cfg.yaml> "
              << "[--camera 0] [--out-dir ./live_stage2] [--seconds 0] [--max-frames 0] [--save-video] [--viewer]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string voc_path;
    std::string yaml_path;
    std::string out_dir = "./live_stage2";
    int cam_idx = 0;
    double max_seconds = 0.0;
    int max_frames = 0;
    bool save_video = false;
    bool use_viewer = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--voc" && i + 1 < argc) voc_path = argv[++i];
        else if (arg == "--yaml" && i + 1 < argc) yaml_path = argv[++i];
        else if (arg == "--camera" && i + 1 < argc) cam_idx = std::atoi(argv[++i]);
        else if (arg == "--out-dir" && i + 1 < argc) out_dir = argv[++i];
        else if (arg == "--seconds" && i + 1 < argc) max_seconds = std::atof(argv[++i]);
        else if (arg == "--max-frames" && i + 1 < argc) max_frames = std::atoi(argv[++i]);
        else if (arg == "--save-video") save_video = true;
        else if (arg == "--viewer") use_viewer = true;
        else if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    if (voc_path.empty() || yaml_path.empty()) {
        printUsage(argv[0]);
        return 1;
    }
    if (!checkFpgaLoadedIfEnabled()) return 1;
    if (!ensureDir(out_dir)) {
        std::cerr << "[ERROR] Cannot create output directory: " << out_dir << "\n";
        return 1;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    cv::VideoCapture cap(cam_idx, cv::CAP_V4L2);
    if (!cap.isOpened()) cap.open(cam_idx);
    if (!cap.isOpened()) {
        std::cerr << "[ERROR] Cannot open /dev/video" << cam_idx << "\n";
        return 1;
    }
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap.set(cv::CAP_PROP_FPS, 30);

    cv::VideoWriter vwriter;
    if (save_video) {
        const std::string vid_path = out_dir + "/live_overlay.mp4";
        vwriter.open(vid_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 20.0, cv::Size(640, 480));
        if (!vwriter.isOpened()) {
            std::cerr << "[WARN] Could not open VideoWriter at " << vid_path << "; continuing without video.\n";
            save_video = false;
        }
    }

    ORB_SLAM3::System SLAM(voc_path, yaml_path, ORB_SLAM3::System::MONOCULAR, use_viewer);

    std::unordered_map<unsigned long, MapPtEntry> map_pts;
    std::vector<PoseEntry> cam_poses;

    using Clock = std::chrono::steady_clock;
    const auto t_start = Clock::now();
    auto t_last_log = t_start;
    double total_track_ms = 0.0;
    int frames = 0;
    int tracked_frames = 0;

    std::cout << "[MONO_LIVE] Capturing from /dev/video" << cam_idx << " -> " << out_dir
              << " (Ctrl+C to stop" << (max_seconds > 0 ? ", or --seconds limit" : "") << ")\n";

    cv::Mat raw, bgr, gray;
    while (!g_stop) {
        if (max_frames > 0 && frames >= max_frames) break;
        const auto now = Clock::now();
        const double elapsed_s = std::chrono::duration<double>(now - t_start).count();
        if (max_seconds > 0.0 && elapsed_s >= max_seconds) break;

        if (!cap.read(raw) || raw.empty()) {
            std::cerr << "[WARN] Camera read failed at frame " << frames << "\n";
            break;
        }
        bgr = fitTo640x480(raw);
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

        const auto t0 = Clock::now();
        const double ts_sec = std::chrono::duration<double>(t0 - t_start).count();
        Sophus::SE3f Tcw = SLAM.TrackMonocular(gray, ts_sec);
        const auto t1 = Clock::now();
        total_track_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
        ++frames;

        const int state = SLAM.GetTrackingState();
        const bool ok = (state == 2 || state == 5);
        std::vector<cv::KeyPoint> kps;
        if (ok) {
            ++tracked_frames;
            Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Vector3f t = Twc.translation();
            const Eigen::Quaternionf q(Twc.unit_quaternion());
            if (std::isfinite(t.x()) && std::isfinite(t.y()) && std::isfinite(t.z())) {
                cam_poses.push_back({ts_sec, t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()});
            }

            std::vector<ORB_SLAM3::MapPoint*> mps = SLAM.GetTrackedMapPoints();
            kps = SLAM.GetTrackedKeyPointsUn();
            const size_t n = std::min(mps.size(), kps.size());
            for (size_t i = 0; i < n; ++i) {
                ORB_SLAM3::MapPoint* pMP = mps[i];
                if (!pMP || pMP->isBad()) continue;
                float x = 0, y = 0, z = 0;
                if (!extractXYZ(pMP->GetWorldPos(), x, y, z)) continue;
                const int px = std::max(0, std::min(639, static_cast<int>(std::lround(kps[i].pt.x))));
                const int py = std::max(0, std::min(479, static_cast<int>(std::lround(kps[i].pt.y))));
                const cv::Vec3b c = bgr.at<cv::Vec3b>(py, px);
                auto it = map_pts.find(pMP->mnId);
                if (it == map_pts.end()) {
                    map_pts.emplace(pMP->mnId, MapPtEntry{x, y, z, c[2], c[1], c[0], 1});
                } else {
                    it->second.x = x;
                    it->second.y = y;
                    it->second.z = z;
                    it->second.obs += 1;
                }
            }
        }

        if (save_video) {
            cv::Mat vis = bgr.clone();
            for (const auto& kp : kps) {
                cv::circle(vis, kp.pt, 3, cv::Scalar(0, 255, 0), 1);
            }
            std::ostringstream oss;
            oss << "F:" << frames << " State:" << state << " Pts:" << map_pts.size();
            cv::putText(vis, oss.str(), cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                        ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 140, 255), 2);
            vwriter.write(vis);
        }

        if (std::chrono::duration<double>(t1 - t_last_log).count() >= 1.0) {
            const double cur_fps = (total_track_ms > 0.0) ? (frames * 1000.0 / total_track_ms) : 0.0;
            std::cout << "[LIVE] frames=" << frames << " tracked=" << tracked_frames
                      << " fps=" << std::fixed << std::setprecision(2) << cur_fps
                      << " map_pts=" << map_pts.size() << " state=" << state << "\n";
            t_last_log = t1;
        }
    }

    cap.release();
    if (save_video) vwriter.release();

    writePly(out_dir + "/map_points.ply", map_pts);
    writeTumTraj(out_dir + "/CameraTrajectory.txt", cam_poses);
    SLAM.SaveKeyFrameTrajectoryTUM(out_dir + "/KeyFrameTrajectory.txt");
    SLAM.Shutdown();

    const double avg_ms = (frames > 0) ? (total_track_ms / frames) : 0.0;
    const double fps = (avg_ms > 0.0) ? (1000.0 / avg_ms) : 0.0;
    std::cout << "[MONO_LIVE_DONE] frames=" << frames << " tracked=" << tracked_frames
              << " poses=" << cam_poses.size() << " map_pts=" << map_pts.size()
              << " avg_ms=" << std::fixed << std::setprecision(2) << avg_ms
              << " fps=" << fps << " out=" << out_dir << "\n";
    return 0;
}
