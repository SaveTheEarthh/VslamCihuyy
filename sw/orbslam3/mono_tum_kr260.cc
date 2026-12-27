// Drop-in headless, multi-map-safe TUM/EuRoC sequence runner for ORB-SLAM3 + KR260 FPGA.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs/imgcodecs.hpp>

#include "System.h"
#include "fpga_orbslam3_runtime.hpp"

namespace {

struct MapPtEntry {
    float x, y, z;
    uint8_t r, g, b;
};

struct PoseEntry {
    double ts;
    float tx, ty, tz;
    float qx, qy, qz, qw;
};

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

bool checkFpgaLoadedIfEnabled() {
    if (!vslam_ps::isFpgaExtractEnabled() && !vslam_ps::isFpgaMatchEnabled()) return true;
    const auto pl_cfg = vslam_pl::FpgaDriverConfig::fromEnv();
    if (!pl_cfg.pl_lib_path.empty() || pl_cfg.pl_backend == "cuda" || pl_cfg.pl_backend == "cpu") {
        std::cout << "[MONO_TUM_KR260] Using PL plugin backend ("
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

bool loadSequence(const std::string& seq_dir,
                  std::vector<std::string>& img_paths,
                  std::vector<double>& timestamps) {
    std::ifstream ifs(seq_dir + "/rgb.txt");
    if (!ifs.is_open()) {
        std::cerr << "[ERROR] Cannot open " << seq_dir << "/rgb.txt\n";
        return false;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        std::istringstream iss(line);
        double ts = 0.0;
        std::string rel;
        if (!(iss >> ts >> rel)) continue;
        timestamps.push_back(ts);
        img_paths.push_back(seq_dir + "/" + rel);
    }
    return !img_paths.empty();
}

size_t normalizeEurocTrajToTum(const std::string& raw_path, const std::string& out_path) {
    std::ifstream ifs(raw_path);
    if (!ifs.is_open()) return 0;
    std::vector<std::string> out_lines;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        std::istringstream iss(line);
        double ts = 0.0, tx = 0.0, ty = 0.0, tz = 0.0, qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
        if (!(iss >> ts >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
        if (ts > 1e12) ts *= 1e-9;
        if (!std::isfinite(ts) || !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz)) continue;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6)
            << ts << " " << tx << " " << ty << " " << tz << " "
            << qx << " " << qy << " " << qz << " " << qw;
        out_lines.push_back(oss.str());
    }
    ifs.close();
    std::remove(raw_path.c_str());
    if (out_lines.empty()) return 0;
    std::ofstream ofs(out_path);
    for (const auto& l : out_lines) ofs << l << "\n";
    return out_lines.size();
}

size_t countTrajLines(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return 0;
    size_t cnt = 0;
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty() && line[0] != '#') ++cnt;
    }
    return cnt;
}

void writeTumTraj(const std::string& path, const std::vector<PoseEntry>& poses) {
    std::ofstream ofs(path);
    ofs << std::fixed << std::setprecision(6);
    for (const auto& p : poses) {
        ofs << p.ts << " " << p.tx << " " << p.ty << " " << p.tz << " "
            << p.qx << " " << p.qy << " " << p.qz << " " << p.qw << "\n";
    }
}

void writePly(const std::string& path, const std::unordered_map<unsigned long, MapPtEntry>& pts) {
    std::vector<const MapPtEntry*> valid;
    valid.reserve(pts.size());
    for (const auto& kv : pts) {
        if (std::isfinite(kv.second.x) && std::isfinite(kv.second.y) && std::isfinite(kv.second.z)) {
            valid.push_back(&kv.second);
        }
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

}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0]
                  << " <ORBvoc.txt> <settings.yaml> <tum_seq_dir> [--save-ply <out.ply>] [--viewer]\n";
        return 1;
    }

    const std::string voc_path = argv[1];
    const std::string yaml_path = argv[2];
    const std::string seq_dir = argv[3];
    std::string ply_path;
    bool use_viewer = false;

    for (int i = 4; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--save-ply" && i + 1 < argc) ply_path = argv[++i];
        else if (arg == "--viewer") use_viewer = true;
        else {
            std::cerr << "Unknown argument: " << arg << "\n";
            return 1;
        }
    }

    if (!checkFpgaLoadedIfEnabled()) return 1;

    std::vector<std::string> img_paths;
    std::vector<double> timestamps;
    if (!loadSequence(seq_dir, img_paths, timestamps)) {
        std::cerr << "[ERROR] No images found in " << seq_dir << "/rgb.txt\n";
        return 1;
    }

    ORB_SLAM3::System SLAM(voc_path, yaml_path, ORB_SLAM3::System::MONOCULAR, use_viewer);

    std::vector<double> vTimesTrack(img_paths.size(), 0.0);
    std::vector<std::vector<PoseEntry>> segments(1);
    std::unordered_map<unsigned long, MapPtEntry> map_pts;
    int lost_streak = 0;

    for (size_t ni = 0; ni < img_paths.size(); ++ni) {
        cv::Mat im = cv::imread(img_paths[ni], cv::IMREAD_UNCHANGED);
        if (im.empty()) {
            std::cerr << "[ERROR] Failed to load image: " << img_paths[ni] << "\n";
            return 1;
        }

        const auto t1 = std::chrono::steady_clock::now();
        Sophus::SE3f Tcw = SLAM.TrackMonocular(im, timestamps[ni]);
        const auto t2 = std::chrono::steady_clock::now();
        vTimesTrack[ni] = std::chrono::duration<double>(t2 - t1).count();

        const int state = SLAM.GetTrackingState();
        if (state == 2 || state == 5) {
            if (lost_streak >= 15 && !segments.back().empty()) {
                segments.emplace_back();
            }
            lost_streak = 0;
            Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Vector3f t = Twc.translation();
            const Eigen::Quaternionf q(Twc.unit_quaternion());
            if (std::isfinite(t.x()) && std::isfinite(t.y()) && std::isfinite(t.z())) {
                segments.back().push_back({timestamps[ni], t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()});
            }

            if (!ply_path.empty()) {
                std::vector<ORB_SLAM3::MapPoint*> mps = SLAM.GetTrackedMapPoints();
                std::vector<cv::KeyPoint> kps = SLAM.GetTrackedKeyPointsUn();
                const size_t n = std::min(mps.size(), kps.size());
                for (size_t i = 0; i < n; ++i) {
                    ORB_SLAM3::MapPoint* pMP = mps[i];
                    if (!pMP || pMP->isBad()) continue;
                    float x = 0, y = 0, z = 0;
                    if (!extractXYZ(pMP->GetWorldPos(), x, y, z)) continue;
                    const int px = std::max(0, std::min(im.cols - 1, static_cast<int>(std::lround(kps[i].pt.x))));
                    const int py = std::max(0, std::min(im.rows - 1, static_cast<int>(std::lround(kps[i].pt.y))));
                    uint8_t r = 180, g = 210, b = 255;
                    if (im.channels() == 3) {
                        const cv::Vec3b c = im.at<cv::Vec3b>(py, px);
                        r = c[2]; g = c[1]; b = c[0];
                    } else if (im.channels() == 1) {
                        r = g = b = im.at<uint8_t>(py, px);
                    }
                    auto it = map_pts.find(pMP->mnId);
                    if (it == map_pts.end()) map_pts.emplace(pMP->mnId, MapPtEntry{x, y, z, r, g, b});
                    else { it->second.x = x; it->second.y = y; it->second.z = z; }
                }
            }
        } else {
            ++lost_streak;
        }
    }

    // Export biggest map (avoids losing Map 0 when Atlas opens an empty Map 1 near sequence end).
    SLAM.SaveKeyFrameTrajectoryEuRoC("KeyFrameTrajectory_raw_euroc.txt");
    size_t kf_cnt = normalizeEurocTrajToTum("KeyFrameTrajectory_raw_euroc.txt", "KeyFrameTrajectory.txt");
    if (kf_cnt == 0) {
        SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
        kf_cnt = countTrajLines("KeyFrameTrajectory.txt");
    }

    SLAM.SaveTrajectoryEuRoC("CameraTrajectory_raw_euroc.txt");
    size_t cam_cnt = normalizeEurocTrajToTum("CameraTrajectory_raw_euroc.txt", "CameraTrajectory.txt");
    if (cam_cnt == 0) {
        const auto best_it = std::max_element(
            segments.begin(), segments.end(),
            [](const std::vector<PoseEntry>& a, const std::vector<PoseEntry>& b) { return a.size() < b.size(); });
        if (best_it != segments.end() && !best_it->empty()) {
            writeTumTraj("CameraTrajectory.txt", *best_it);
            cam_cnt = best_it->size();
        }
    }

    if (!ply_path.empty()) writePly(ply_path, map_pts);

    SLAM.Shutdown();

    std::sort(vTimesTrack.begin(), vTimesTrack.end());
    double total = 0.0;
    for (double t : vTimesTrack) total += t;
    const double med = vTimesTrack[vTimesTrack.size() / 2];
    const double mean = total / static_cast<double>(vTimesTrack.size());

    std::cout << "-------\n\n"
              << "median tracking time: " << med << "\n"
              << "mean tracking time: " << mean << "\n"
              << "[MONO_TUM_KR260] frames=" << img_paths.size()
              << " kf_poses=" << kf_cnt << " cam_poses=" << cam_cnt << "\n";
    return 0;
}
