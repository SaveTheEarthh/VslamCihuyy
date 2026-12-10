// ============================================================================
// vslam_kr260_node.cpp
// Optional ROS 2 Humble node wrapping Kria KR260 `FpgaVslamDriver` (+ optional
// full ORB-SLAM3 tracking backend when built with `-DENABLE_ORBSLAM3=ON`).
// ============================================================================

#include "fpga_vslam_driver.hpp"
#include "orbslam3_bridge.hpp"

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <tf2_ros/transform_broadcaster.h>

#ifdef ENABLE_ORBSLAM3
#include "System.h"
#endif

#include <memory>
#include <string>

class VslamKr260Node : public rclcpp::Node {
public:
    VslamKr260Node() : Node("vslam_kr260_node") {
        pl_uio_         = declare_parameter<std::string>("pl_uio", "/dev/uio2");
        dma0_uio_       = declare_parameter<std::string>("dma0_uio", "/dev/uio0");
        dma1_uio_       = declare_parameter<std::string>("dma1_uio", "/dev/uio1");
        udmabuf_        = declare_parameter<std::string>("udmabuf", "udmabuf0");
        addr_32bit_     = declare_parameter<bool>("addr_32bit_only", true);
        fast_thr_       = declare_parameter<int>("fast_thr", vslam_cfg::FAST_THR);
        max_features_   = declare_parameter<int>("max_features", vslam_cfg::BACKEND_MAX_FEATURES);
        image_topic_    = declare_parameter<std::string>("image_topic", "/camera/image_raw");
        camera_frame_   = declare_parameter<std::string>("frame_id", "camera_link");
        map_frame_      = declare_parameter<std::string>("map_frame", "map");
        pub_debug_img_  = declare_parameter<bool>("publish_debug_image", true);

        vslam_pl::FpgaDriverConfig cfg;
        cfg.pl_uio          = pl_uio_;
        cfg.dma0_uio        = dma0_uio_;
        cfg.dma1_uio        = dma1_uio_;
        cfg.udmabuf_name    = udmabuf_;
        cfg.addr_32bit_only = addr_32bit_;

        drv_ = std::make_unique<vslam_ps::FpgaVslamDriver>(cfg);
        RCLCPP_INFO(
            get_logger(),
            "KR260 PL probed: IMG_DIM=%ux%u (pl=%s dma0=%s dma1=%s udmabuf=%s)",
            drv_->imgWidth(), drv_->imgHeight(),
            cfg.pl_uio.c_str(), cfg.dma0_uio.c_str(), cfg.dma1_uio.c_str(), cfg.udmabuf_name.c_str());

#ifdef ENABLE_ORBSLAM3
        const std::string vocab = declare_parameter<std::string>("voc_path", "ORBvoc.txt");
        const std::string settings = declare_parameter<std::string>("settings_path", "kr260_mono_orbslam3.yaml");
        const bool viewer = declare_parameter<bool>("use_viewer", false);
        slam_ = std::make_unique<ORB_SLAM3::System>(
            vocab, settings, ORB_SLAM3::System::MONOCULAR, viewer);
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/vslam/pose", 10);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/vslam/path", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        path_msg_.header.frame_id = map_frame_;
#endif

        feat_cnt_pub_ = create_publisher<std_msgs::msg::UInt32>("/vslam/features_count", 10);
        if (pub_debug_img_) {
            debug_img_pub_ = create_publisher<sensor_msgs::msg::Image>("/vslam/debug_image", 10);
        }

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
    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvShare(msg, "mono8");
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s", e.what());
            return;
        }

        const uint64_t ts_ns =
            static_cast<uint64_t>(msg->header.stamp.sec) * 1000000000ULL +
            static_cast<uint64_t>(msg->header.stamp.nanosec);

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

        if (pub_debug_img_ && debug_img_pub_) {
            cv::Mat vis;
            cv::cvtColor(cv_ptr->image, vis, cv::COLOR_GRAY2BGR);
            const float sx = static_cast<float>(vis.cols) / static_cast<float>(drv_->imgWidth());
            const float sy = static_cast<float>(vis.rows) / static_cast<float>(drv_->imgHeight());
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
        if (slam_) {
            cv::Mat gray_resized;
            if (cv_ptr->image.cols != drv_->imgWidth() || cv_ptr->image.rows != drv_->imgHeight()) {
                cv::resize(cv_ptr->image, gray_resized, cv::Size(drv_->imgWidth(), drv_->imgHeight()));
            } else {
                gray_resized = cv_ptr->image;
            }
            const double ts_sec = static_cast<double>(ts_ns) * 1e-9;
            Sophus::SE3f Tcw = slam_->TrackMonocular(gray_resized, ts_sec);
            Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Vector3f t = Twc.translation();
            const Eigen::Quaternionf q(Twc.unit_quaternion());

            geometry_msgs::msg::PoseStamped ps;
            ps.header.stamp       = msg->header.stamp;
            ps.header.frame_id    = map_frame_;
            ps.pose.position.x    = t.x();
            ps.pose.position.y    = t.y();
            ps.pose.position.z    = t.z();
            ps.pose.orientation.x = q.x();
            ps.pose.orientation.y = q.y();
            ps.pose.orientation.z = q.z();
            ps.pose.orientation.w = q.w();
            pose_pub_->publish(ps);

            path_msg_.header.stamp = msg->header.stamp;
            path_msg_.poses.push_back(ps);
            path_pub_->publish(path_msg_);

            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header                  = ps.header;
            tf_msg.child_frame_id          = camera_frame_;
            tf_msg.transform.translation.x = t.x();
            tf_msg.transform.translation.y = t.y();
            tf_msg.transform.translation.z = t.z();
            tf_msg.transform.rotation      = ps.pose.orientation;
            tf_broadcaster_->sendTransform(tf_msg);
        }
#endif
    }

    std::string pl_uio_, dma0_uio_, dma1_uio_, udmabuf_;
    std::string image_topic_, camera_frame_, map_frame_;
    bool        addr_32bit_    = true;
    bool        pub_debug_img_ = true;
    int         fast_thr_      = vslam_cfg::FAST_THR;
    int         max_features_  = vslam_cfg::BACKEND_MAX_FEATURES;
    uint32_t    frame_id_      = 0;

    std::unique_ptr<vslam_ps::FpgaVslamDriver> drv_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr      feat_cnt_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr    debug_img_pub_;

#ifdef ENABLE_ORBSLAM3
    std::unique_ptr<ORB_SLAM3::System>                slam_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr             path_pub_;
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
