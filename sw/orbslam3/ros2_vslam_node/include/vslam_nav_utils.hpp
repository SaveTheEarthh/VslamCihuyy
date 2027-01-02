#pragma once

// Pure C++17 + Eigen navigation helpers shared by vslam_kr260_node and unit tests.
// Matches ORB_SLAM3::Tracking::eTrackingState values without pulling in ORB-SLAM3 or ROS headers.

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>

namespace vslam_nav {

enum class TrackingState : int {
    SYSTEM_NOT_READY = -1,
    NO_IMAGES_YET    = 0,
    NOT_INITIALIZED  = 1,
    OK               = 2,
    RECENTLY_LOST    = 3,
    LOST             = 4,
    OK_KLT           = 5
};

inline bool isTrackingOk(int state) {
    return state == static_cast<int>(TrackingState::OK) ||
           state == static_cast<int>(TrackingState::OK_KLT);
}

inline const char* trackingStateName(int state) {
    switch (static_cast<TrackingState>(state)) {
        case TrackingState::SYSTEM_NOT_READY: return "SYSTEM_NOT_READY";
        case TrackingState::NO_IMAGES_YET:    return "NO_IMAGES_YET";
        case TrackingState::NOT_INITIALIZED:  return "NOT_INITIALIZED";
        case TrackingState::OK:               return "OK";
        case TrackingState::RECENTLY_LOST:    return "RECENTLY_LOST";
        case TrackingState::LOST:             return "LOST";
        case TrackingState::OK_KLT:           return "OK_KLT";
        default:                              return "UNKNOWN";
    }
}

inline bool parseTransform4x4(const std::vector<double>& vals, Eigen::Matrix4f& T_out) {
    if (vals.size() != 16) {
        return false;
    }
    Eigen::Matrix4d M;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            const double v = vals[static_cast<size_t>(r * 4 + c)];
            if (!std::isfinite(v)) {
                return false;
            }
            M(r, c) = v;
        }
    }
    const Eigen::RowVector4d bottom_expected(0.0, 0.0, 0.0, 1.0);
    if ((M.row(3) - bottom_expected).norm() > 1e-4) {
        return false;
    }
    const Eigen::Matrix3d R = M.block<3, 3>(0, 0);
    if ((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() >= 1e-2) {
        return false;
    }
    if (R.determinant() <= 0.9) {
        return false;
    }
    // Polar re-orthogonalization via SVD to eliminate minor float drift.
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R_orth = svd.matrixU() * svd.matrixV().transpose();
    if (R_orth.determinant() < 0.0) {
        Eigen::Matrix3d U = svd.matrixU();
        U.col(2) *= -1.0;
        R_orth = U * svd.matrixV().transpose();
    }
    T_out.setIdentity();
    T_out.block<3, 3>(0, 0) = R_orth.cast<float>();
    T_out.block<3, 1>(0, 3) = M.block<3, 1>(0, 3).cast<float>();
    return T_out.allFinite();
}

struct Pose6D {
    Eigen::Vector3f t = Eigen::Vector3f::Zero();
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
    bool valid = false;
};

// Given T_cw (world -> camera) and T_bc (camera -> body/IMU), compute T_wb = T_wc * T_bc^-1.
inline Pose6D cameraPoseToBodyPose(
    const Eigen::Matrix3f& R_cw,
    const Eigen::Vector3f& t_cw,
    const Eigen::Matrix4f& T_bc) {
    Pose6D out;
    if (!R_cw.allFinite() || !t_cw.allFinite() || !T_bc.allFinite()) {
        return out;
    }
    const Eigen::Matrix3f R_wc = R_cw.transpose();
    const Eigen::Vector3f t_wc = -(R_wc * t_cw);

    const Eigen::Matrix3f R_bc = T_bc.block<3, 3>(0, 0);
    const Eigen::Vector3f t_bc = T_bc.block<3, 1>(0, 3);
    const Eigen::Matrix3f R_cb = R_bc.transpose();
    const Eigen::Vector3f t_cb = -(R_cb * t_bc);

    const Eigen::Matrix3f R_wb = R_wc * R_cb;
    const Eigen::Vector3f t_wb = R_wc * t_cb + t_wc;
    if (!R_wb.allFinite() || !t_wb.allFinite()) {
        return out;
    }
    Eigen::Quaternionf q(R_wb);
    const float qn = q.norm();
    if (!std::isfinite(qn) || qn < 1e-6f) {
        return out;
    }
    q.normalize();
    if (q.w() < 0.0f) {
        q.coeffs() = -q.coeffs();
    }
    if (!q.coeffs().allFinite()) {
        return out;
    }
    out.t = t_wb;
    out.q = q;
    out.valid = true;
    return out;
}

struct ImuSample {
    double ts_sec = 0.0;
    Eigen::Vector3f acc = Eigen::Vector3f::Zero();
    Eigen::Vector3f gyro = Eigen::Vector3f::Zero();
};

class ImuBuffer {
public:
    explicit ImuBuffer(size_t max_size = 4096)
        : max_size_(std::max<size_t>(1, max_size)) {}

    void push(const ImuSample& sample) {
        if (!std::isfinite(sample.ts_sec) ||
            !sample.acc.allFinite() ||
            !sample.gyro.allFinite()) {
            return;
        }
        std::lock_guard<std::mutex> lk(mu_);
        if (buf_.empty() || sample.ts_sec >= buf_.back().ts_sec) {
            buf_.push_back(sample);
        } else {
            auto it = std::upper_bound(
                buf_.begin(), buf_.end(), sample.ts_sec,
                [](double ts, const ImuSample& s) { return ts < s.ts_sec; });
            buf_.insert(it, sample);
        }
        while (buf_.size() > max_size_) {
            buf_.pop_front();
        }
    }

    std::vector<ImuSample> popUpTo(double cam_ts_sec) {
        std::vector<ImuSample> out;
        std::lock_guard<std::mutex> lk(mu_);
        while (!buf_.empty() && buf_.front().ts_sec <= cam_ts_sec) {
            out.push_back(buf_.front());
            buf_.pop_front();
        }
        return out;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lk(mu_);
        return buf_.size();
    }

    void clear() {
        std::lock_guard<std::mutex> lk(mu_);
        buf_.clear();
    }

private:
    size_t max_size_;
    mutable std::mutex mu_;
    std::deque<ImuSample> buf_;
};

struct Point3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

inline size_t packXyzFloat32(const std::vector<Point3f>& pts, std::vector<uint8_t>& out) {
    out.clear();
    out.reserve(pts.size() * 12u);
    size_t count = 0;
    uint8_t buf[12];
    for (const Point3f& p : pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            continue;
        }
        std::memcpy(buf + 0, &p.x, sizeof(float));
        std::memcpy(buf + 4, &p.y, sizeof(float));
        std::memcpy(buf + 8, &p.z, sizeof(float));
        out.insert(out.end(), buf, buf + 12);
        ++count;
    }
    return count;
}

}  // namespace vslam_nav
