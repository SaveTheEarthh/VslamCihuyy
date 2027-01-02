"""Launch VslamCihuyy KR260 ROS 2 node (optionally paired with a USB UVC camera)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("pl_uio", default_value="/dev/uio2"),
        DeclareLaunchArgument("dma0_uio", default_value="/dev/uio0"),
        DeclareLaunchArgument("dma1_uio", default_value="/dev/uio1"),
        DeclareLaunchArgument("udmabuf", default_value="udmabuf0"),
        DeclareLaunchArgument("addr_32bit_only", default_value="true"),
        DeclareLaunchArgument("use_fpga", default_value="true"),
        DeclareLaunchArgument("use_imu", default_value="false"),
        DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
        DeclareLaunchArgument("fast_thr", default_value="20"),
        DeclareLaunchArgument("max_features", default_value="450"),
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("body_frame", default_value="base_link"),
        DeclareLaunchArgument("publish_debug_image", default_value="true"),
        DeclareLaunchArgument("publish_vision_pose", default_value="true"),
        DeclareLaunchArgument("vision_pose_topic", default_value="/mavros/vision_pose/pose"),
        DeclareLaunchArgument("publish_map_points", default_value="true"),
        DeclareLaunchArgument("voc_path", default_value="ORBvoc.txt"),
        DeclareLaunchArgument("settings_path", default_value="kr260_mono_orbslam3.yaml"),
        DeclareLaunchArgument("use_viewer", default_value="false"),

        Node(
            package="ros2_vslam_node",
            executable="vslam_kr260_node",
            name="vslam_kr260_node",
            output="screen",
            parameters=[{
                "pl_uio": LaunchConfiguration("pl_uio"),
                "dma0_uio": LaunchConfiguration("dma0_uio"),
                "dma1_uio": LaunchConfiguration("dma1_uio"),
                "udmabuf": LaunchConfiguration("udmabuf"),
                "addr_32bit_only": LaunchConfiguration("addr_32bit_only"),
                "use_fpga": LaunchConfiguration("use_fpga"),
                "use_imu": LaunchConfiguration("use_imu"),
                "imu_topic": LaunchConfiguration("imu_topic"),
                "fast_thr": LaunchConfiguration("fast_thr"),
                "max_features": LaunchConfiguration("max_features"),
                "image_topic": LaunchConfiguration("image_topic"),
                "body_frame": LaunchConfiguration("body_frame"),
                "publish_debug_image": LaunchConfiguration("publish_debug_image"),
                "publish_vision_pose": LaunchConfiguration("publish_vision_pose"),
                "vision_pose_topic": LaunchConfiguration("vision_pose_topic"),
                "publish_map_points": LaunchConfiguration("publish_map_points"),
                "voc_path": LaunchConfiguration("voc_path"),
                "settings_path": LaunchConfiguration("settings_path"),
                "use_viewer": LaunchConfiguration("use_viewer"),
            }],
        ),

        # Optional USB 3.0 UVC camera node on KR260 (install `ros-humble-v4l2-camera`):
        # Node(
        #     package="v4l2_camera",
        #     executable="v4l2_camera_node",
        #     name="uvc_camera",
        #     parameters=[{"image_size": [640, 480], "pixel_format": "YUYV"}],
        #     remappings=[("image_raw", "/camera/image_raw")],
        # ),
    ])
