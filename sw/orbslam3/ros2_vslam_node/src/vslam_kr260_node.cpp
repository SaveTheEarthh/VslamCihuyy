// ============================================================================
// vslam_kr260_node.cpp
// ROS 2 Humble node wrapping Kria KR260 `FpgaVslamDriver` (standalone PL mode)
// or full ORB-SLAM3 tracking/BA/loop-closing (`-DENABLE_ORBSLAM3=ON`) with:
//   - Single-path feature extraction (no double FPGA extraction in ORB-SLAM3 mode)
//   - Tracking-state gating + /vslam/tracking_state & /vslam/tracking_ok status
//   - Camera-to-body extrinsic transform (T_bc -> T_wb) + MAVROS vision_pose output
//   - Optional IMU_MONOCULAR mode with bounded thread-safe IMU buffer
//   - Throttled live PointCloud2 export (/vslam/map_points)
// ============================================================================

#include "fpga_vslam_driver.hpp"
#include "orbslam3_bridge.hpp"
#include "vslam_nav_utils.hpp"

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <tf2_ros/transform_broadcaster.h>

#ifdef ENABLE_ORBSLAM3
#include "ImuTypes.h"
#include "MapPoint.h"
#include "System.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

inline uint64_t stampToNs(const sensor_msgs::msg::Image& msg) {
    return static_cast<uint64_t>(msg.header.stamp.sec) * 1000000000ULL +
           static_cast<uint64_t>(msg.header.stamp.nanosec);
}

#ifdef ENABLE_ORBSLAM3
inline uint64_t stampToNs(const sensor_msgs::msg::Imu& msg) {
    return static_cast<uint64_t>(msg.header.stamp.sec) * 1000000000ULL +
           static_cast<uint64_t>(msg.header.stamp.nanosec);
}

inline bool extractXYZ(const Eigen::Vector3f& p, float& x, float& y, float& z) {
    x = p.x();
    y = p.y();
    z = p.z();
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

inline bool extractXYZ(const cv::Mat& p, float& x, float& y, float& z) {
    if (p.empty() || p.total() < 3) {
        return false;
    }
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

inline geometry_msgs::msg::PoseStamped makePoseMsg(
    const sensor_msgs::msg::Image& src,
    const std::string& frame_id,
    const vslam_nav::Pose6D& pose) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp       = src.header.stamp;
    msg.header.frame_id    = frame_id;
    msg.pose.position.x    = static_cast<double>(pose.t.x());
    msg.pose.position.y    = static_cast<double>(pose.t.y());
    msg.pose.position.z    = static_cast<double>(pose.t.z());
    msg.pose.orientation.x = static_cast<double>(pose.q.x());
    msg.pose.orientation.y = static_cast<double>(pose.q.y());
    msg.pose.orientation.z = static_cast<double>(pose.q.z());
    msg.pose.orientation.w = static_cast<double>(pose.q.w());
    return msg;
}
#endif

}  // namespace

class VslamKr260Node : public rclcpp::Node {
public:
    VslamKr260Node() : Node("vslam_kr260_node") {
        pl_uio_               = declare_parameter<std::string>("pl_uio", "/dev/uio2");
        dma0_uio_             = declare_parameter<std::string>("dma0_uio", "/dev/uio0");
        dma1_uio_             = declare_parameter<std::string>("dma1_uio", "/dev/uio1");
        udmabuf_              = declare_parameter<std::string>("udmabuf", "udmabuf0");
        addr_32bit_           = declare_parameter<bool>("addr_32bit_only", true);
        use_fpga_             = declare_parameter<bool>("use_fpga", false);
        use_imu_              = declare_parameter<bool>("use_imu", false);
        imu_topic_            = declare_parameter<std::string>("imu_topic", "/imu/data");
        fast_thr_             = declare_parameter<int>("fast_thr", vslam_cfg::FAST_THR);
        max_features_         = declare_parameter<int>("max_features", vslam_cfg::BACKEND_MAX_FEATURES);
        image_topic_          = declare_parameter<std::string>("image_topic", "/camera/image_raw");
        camera_frame_         = declare_parameter<std::string>("frame_id", "camera_link");
        body_frame_           = declare_parameter<std::string>("body_frame", "base_link");
        map_frame_            = declare_parameter<std::string>("map_frame", "map");
        pub_debug_img_        = declare_parameter<bool>("publish_debug_image", true);
        pub_vision_pose_      = declare_parameter<bool>("publish_vision_pose", true);
        vision_pose_topic_    = declare_parameter<std::string>("vision_pose_topic", "/mavros/vision_pose/pose");
        pub_map_points_       = declare_parameter<bool>("publish_map_points", true);
        map_points_period_ms_ = std::max(0, declare_parameter<int>("map_points_period_ms", 200));
        max_path_length_      = std::max(0, declare_parameter<int>("max_path_length", 2000));
        max_map_points_       = std::max(1, declare_parameter<int>("max_map_points", 20000));
        image_width_          = std::max(1, declare_parameter<int>("image_width", 640));
        image_height_         = std::max(1, declare_parameter<int>("image_height", 480));

        const std::vector<double> default_t_bc = {
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
        };
        const std::vector<double> t_bc_vals =
            declare_parameter<std::vector<double>>("t_bc_row_major", default_t_bc);
        if (!vslam_nav::parseTransform4x4(t_bc_vals, T_bc_)) {
            RCLCPP_ERROR(get_logger(), "Invalid t_bc_row_major parameter (need finite 4x4 SE(3) matrix).");
            throw std::invalid_argument("Invalid t_bc_row_major parameter");
        }

        feat_cnt_pub_ = create_publisher<std_msgs::msg::UInt32>("/vslam/features_count", 10);
        if (pub_debug_img_) {
            debug_img_pub_ = create_publisher<sensor_msgs::msg::Image>("/vslam/debug_image", 10);
        }

#ifdef ENABLE_ORBSLAM3
        // Configure ORB-SLAM3's internal hook once (overwrite=0 preserves explicit shell env overrides).
        // Never construct a separate FpgaVslamDriver here, avoiding double DMA0 extraction per frame.
        setenv("VSLAM_USE_FPGA", use_fpga_ ? "1" : "0", 0);

        const std::string vocab = declare_parameter<std::string>("voc_path", "ORBvoc.txt");
        const std::string settings = declare_parameter<std::string>("settings_path", "kr260_mono_orbslam3.yaml");
        const bool viewer = declare_parameter<bool>("use_viewer", false);
        const auto sensor_mode =
            use_imu_ ? ORB_SLAM3::System::IMU_MONOCULAR : ORB_SLAM3::System::MONOCULAR;
        slam_ = std::make_unique<ORB_SLAM3::System>(vocab, settings, sensor_mode, viewer);

        RCLCPP_INFO(
            get_logger(),
            "ORB-SLAM3 mode=%s use_fpga=%s (body_frame=%s map_frame=%s)",
            use_imu_ ? "IMU_MONOCULAR" : "MONOCULAR",
            use_fpga_ ? "true" : "false",
            body_frame_.c_str(),
            map_frame_.c_str());

        pose_pub_        = create_publisher<geometry_msgs::msg::PoseStamped>("/vslam/pose", 10);
        path_pub_        = create_publisher<nav_msgs::msg::Path>("/vslam/path", 10);
        track_state_pub_ = create_publisher<std_msgs::msg::Int32>("/vslam/tracking_state", 10);
        track_ok_pub_    = create_publisher<std_msgs::msg::Bool>("/vslam/tracking_ok", 10);
        if (pub_vision_pose_) {
            vision_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(vision_pose_topic_, 10);
        }
        if (pub_map_points_) {
            map_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/vslam/map_points", 10);
        }
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        path_msg_.header.frame_id = map_frame_;

        if (use_imu_) {
            imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic_,
                rclcpp::SensorDataQoS(),
                std::bind(&VslamKr260Node::onImu, this, std::placeholders::_1));
        }
#else
        if (use_fpga_) {
            vslam_pl::FpgaDriverConfig cfg;
            cfg.pl_uio          = pl_uio_;
            cfg.dma0_uio        = dma0_uio_;
            cfg.dma1_uio        = dma1_uio_;
            cfg.udmabuf_name    = udmabuf_;
            cfg.addr_32bit_only = addr_32bit_;

            drv_ = std::make_unique<vslam_ps::FpgaVslamDriver>(cfg);
            image_width_  = drv_->imgWidth();
            image_height_ = drv_->imgHeight();
            RCLCPP_INFO(
                get_logger(),
                "Standalone KR260 PL probed: IMG_DIM=%ux%u (pl=%s dma0=%s dma1=%s udmabuf=%s)",
                drv_->imgWidth(), drv_->imgHeight(),
                cfg.pl_uio.c_str(), cfg.dma0_uio.c_str(), cfg.dma1_uio.c_str(), cfg.udmabuf_name.c_str());
        } else {
            RCLCPP_WARN(
                get_logger(),
                "Built without ENABLE_ORBSLAM3 and use_fpga=false; node is idle (no extractor or tracker active).");
        }
#endif

        img_sub_ = create_subscription<sensor_msgs::msg::Image>(
            image_topic_,
            rclcpp::SensorDataQoS(),
            std::bind(&VslamKr260Node::onImage, this, std::placeholders::_1));
    }

    ~VslamKr260Node() override {
#ifdef ENABLE_ORBSLAM3
        if (slam_) {
            slam_->Shutdown();
        }
#endif
    }

private:
    void publishDebugOverlay(
        const sensor_msgs::msg::Image::ConstSharedPtr& msg,
        const cv::Mat& gray,
        const std::vector<cv::KeyPoint>& kps,
        int src_w,
        int src_h) {
        if (!pub_debug_img_ || !debug_img_pub_) {
            return;
        }
        cv::Mat vis;
        cv::cvtColor(gray, vis, cv::COLOR_GRAY2BGR);
        const float sx = static_cast<float>(vis.cols) / static_cast<float>(std::max(1, src_w));
        const float sy = static_cast<float>(vis.rows) / static_cast<float>(std::max(1, src_h));
        for (const auto& kp : kps) {
            cv::circle(
                vis,
                cv::Point(static_cast<int>(kp.pt.x * sx), static_cast<int>(kp.pt.y * sy)),
                3, cv::Scalar(0, 255, 0), 1);
        }
        auto out_img = cv_bridge::CvImage(msg->header, "bgr8", vis).toImageMsg();
        debug_img_pub_->publish(*out_img);
    }

#ifdef ENABLE_ORBSLAM3
    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        vslam_nav::ImuSample sample;
        sample.ts_sec = static_cast<double>(stampToNs(*msg)) * 1e-9;
        sample.acc = Eigen::Vector3f(
            static_cast<float>(msg->linear_acceleration.x),
            static_cast<float>(msg->linear_acceleration.y),
            static_cast<float>(msg->linear_acceleration.z));
        sample.gyro = Eigen::Vector3f(
            static_cast<float>(msg->angular_velocity.x),
            static_cast<float>(msg->angular_velocity.y),
            static_cast<float>(msg->angular_velocity.z));
        imu_buf_.push(sample);
    }

    void updateAndMaybePublishMapPoints(
        const sensor_msgs::msg::Image& msg,
        uint64_t ts_ns,
        const std::vector<ORB_SLAM3::MapPoint*>& tracked_mps) {
        if (!pub_map_points_ || !map_points_pub_) {
            return;
        }
        const size_t cap = static_cast<size_t>(max_map_points_);
        for (ORB_SLAM3::MapPoint* pMP : tracked_mps) {
            if (!pMP || pMP->isBad()) {
                continue;
            }
            float x = 0.0f, y = 0.0f, z = 0.0f;
            if (!extractXYZ(pMP->GetWorldPos(), x, y, z)) {
                continue;
            }
            auto it = map_pts_.find(pMP->mnId);
            if (it == map_pts_.end()) {
                while (map_pts_.size() >= cap && !map_pt_order_.empty()) {
                    const unsigned long old_id = map_pt_order_.front();
                    map_pt_order_.pop_front();
                    map_pts_.erase(old_id);
                }
                map_pts_.emplace(pMP->mnId, vslam_nav::Point3f{x, y, z});
                map_pt_order_.push_back(pMP->mnId);
            } else {
                it->second = vslam_nav::Point3f{x, y, z};
            }
        }

        const uint64_t period_ns = static_cast<uint64_t>(map_points_period_ms_) * 1000000ULL;
        if (last_mp_pub_ns_ != 0 && ts_ns >= last_mp_pub_ns_ && (ts_ns - last_mp_pub_ns_) < period_ns) {
            return;
        }
        last_mp_pub_ns_ = ts_ns;

        std::vector<vslam_nav::Point3f> pts;
        pts.reserve(map_pts_.size());
        for (const auto& kv : map_pts_) {
            pts.push_back(kv.second);
        }

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp    = msg.header.stamp;
        cloud.header.frame_id = map_frame_;
        cloud.height          = 1;
        cloud.is_bigendian    = false;
        cloud.is_dense        = true;
        cloud.point_step      = 12;

        sensor_msgs::msg::PointField fx, fy, fz;
        fx.name = "x"; fx.offset = 0; fx.datatype = sensor_msgs::msg::PointField::FLOAT32; fx.count = 1;
        fy.name = "y"; fy.offset = 4; fy.datatype = sensor_msgs::msg::PointField::FLOAT32; fy.count = 1;
        fz.name = "z"; fz.offset = 8; fz.datatype = sensor_msgs::msg::PointField::FLOAT32; fz.count = 1;
        cloud.fields = {fx, fy, fz};

        const size_t n_pts = vslam_nav::packXyzFloat32(pts, cloud.data);
        cloud.width    = static_cast<uint32_t>(n_pts);
        cloud.row_step = cloud.width * cloud.point_step;
        map_points_pub_->publish(cloud);
    }
#endif

    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvShare(msg, "mono8");
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s", e.what());
            return;
        }

        const uint64_t ts_ns = stampToNs(*msg);

#ifdef ENABLE_ORBSLAM3
        if (!slam_) {
            return;
        }
        cv::Mat gray_input = cv_ptr->image;
        if (gray_input.cols != image_width_ || gray_input.rows != image_height_) {
            cv::resize(gray_input, gray_input, cv::Size(image_width_, image_height_));
        }
        const double ts_sec = static_cast<double>(ts_ns) * 1e-9;

        std::vector<ORB_SLAM3::IMU::Point> vImuMeas;
        if (use_imu_) {
            if (has_first_cam_frame_) {
                const auto popped = imu_buf_.popUpTo(ts_sec);
                vImuMeas.reserve(popped.size());
                for (const auto& s : popped) {
                    vImuMeas.emplace_back(
                        s.acc.x(), s.acc.y(), s.acc.z(),
                        s.gyro.x(), s.gyro.y(), s.gyro.z(),
                        s.ts_sec);
                }
            } else {
                has_first_cam_frame_ = true;
            }
        }

        const Sophus::SE3f Tcw = use_imu_
            ? slam_->TrackMonocular(gray_input, ts_sec, vImuMeas)
            : slam_->TrackMonocular(gray_input, ts_sec);
        const int state = slam_->GetTrackingState();

        std::vector<cv::KeyPoint> kps = slam_->GetTrackedKeyPointsUn();
        std_msgs::msg::UInt32 cnt_msg;
        cnt_msg.data = static_cast<uint32_t>(kps.size());
        feat_cnt_pub_->publish(cnt_msg);
        publishDebugOverlay(msg, cv_ptr->image, kps, gray_input.cols, gray_input.rows);

        const vslam_nav::Pose6D cam_pose =
            vslam_nav::cameraPoseToBodyPose(Tcw.rotationMatrix(), Tcw.translation(), Eigen::Matrix4f::Identity());
        const vslam_nav::Pose6D body_pose =
            vslam_nav::cameraPoseToBodyPose(Tcw.rotationMatrix(), Tcw.translation(), T_bc_);
        const bool tracking_ok =
            vslam_nav::isTrackingOk(state) && cam_pose.valid && body_pose.valid;

        std_msgs::msg::Int32 st_msg;
        st_msg.data = state;
        track_state_pub_->publish(st_msg);

        std_msgs::msg::Bool ok_msg;
        ok_msg.data = tracking_ok;
        track_ok_pub_->publish(ok_msg);

        if (!tracking_ok) {
            return;
        }

        const auto cam_ps  = makePoseMsg(*msg, map_frame_, cam_pose);
        const auto body_ps = makePoseMsg(*msg, map_frame_, body_pose);
        pose_pub_->publish(cam_ps);
        if (pub_vision_pose_ && vision_pose_pub_) {
            vision_pose_pub_->publish(body_ps);
        }

        if (max_path_length_ > 0) {
            const size_t max_len = static_cast<size_t>(max_path_length_);
            while (path_msg_.poses.size() >= max_len) {
                path_msg_.poses.erase(path_msg_.poses.begin());
            }
            path_msg_.header.stamp = msg->header.stamp;
            path_msg_.poses.push_back(body_ps);
            path_pub_->publish(path_msg_);
        }

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header                  = body_ps.header;
        tf_msg.child_frame_id          = body_frame_;
        tf_msg.transform.translation.x = body_ps.pose.position.x;
        tf_msg.transform.translation.y = body_ps.pose.position.y;
        tf_msg.transform.translation.z = body_ps.pose.position.z;
        tf_msg.transform.rotation      = body_ps.pose.orientation;
        tf_broadcaster_->sendTransform(tf_msg);

        if (pub_map_points_) {
            updateAndMaybePublishMapPoints(*msg, ts_ns, slam_->GetTrackedMapPoints());
        }
#else
        if (!drv_) {
            return;
        }
        std::vector<cv::KeyPoint> kps;
        cv::Mat descs;
        vslam_ps::ExtractStats st;
        try {
            vslam_ps::fpgaExtractToOrbSlam3(
                *drv_, cv_ptr->image, frame_id_++, ts_ns, max_features_,
                kps, descs, static_cast<uint8_t>(fast_thr_), true, &st);
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "PL extract error: %s", e.what());
            return;
        }

        std_msgs::msg::UInt32 cnt_msg;
        cnt_msg.data = static_cast<uint32_t>(kps.size());
        feat_cnt_pub_->publish(cnt_msg);
        publishDebugOverlay(msg, cv_ptr->image, kps, drv_->imgWidth(), drv_->imgHeight());
#endif
    }

    std::string pl_uio_, dma0_uio_, dma1_uio_, udmabuf_;
    std::string image_topic_, imu_topic_, camera_frame_, body_frame_, map_frame_, vision_pose_topic_;
    bool        addr_32bit_           = true;
    bool        use_fpga_             = false;
    bool        use_imu_              = false;
    bool        pub_debug_img_        = true;
    bool        pub_vision_pose_      = true;
    bool        pub_map_points_       = true;
    int         fast_thr_             = vslam_cfg::FAST_THR;
    int         max_features_         = vslam_cfg::BACKEND_MAX_FEATURES;
    int         map_points_period_ms_ = 200;
    int         max_path_length_      = 2000;
    int         max_map_points_       = 20000;
    int         image_width_          = 640;
    int         image_height_         = 480;
    Eigen::Matrix4f T_bc_             = Eigen::Matrix4f::Identity();

#ifndef ENABLE_ORBSLAM3
    uint32_t frame_id_ = 0;
    std::unique_ptr<vslam_ps::FpgaVslamDriver> drv_;
#endif
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr      feat_cnt_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr    debug_img_pub_;

#ifdef ENABLE_ORBSLAM3
    bool                                                          has_first_cam_frame_ = false;
    uint64_t                                                      last_mp_pub_ns_      = 0;
    vslam_nav::ImuBuffer                                          imu_buf_;
    std::unordered_map<unsigned long, vslam_nav::Point3f>         map_pts_;
    std::deque<unsigned long>                                     map_pt_order_;
    std::unique_ptr<ORB_SLAM3::System>                            slam_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr        imu_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr vision_pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr             path_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr            track_state_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr             track_ok_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr   map_points_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster>                tf_broadcaster_;
    nav_msgs::msg::Path                                           path_msg_;
#endif
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VslamKr260Node>());
    rclcpp::shutdown();
    return 0;
}
