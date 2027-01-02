cmake_minimum_required(VERSION 3.16)
project(ros2_vslam_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(ENABLE_ORBSLAM3 "Link full ORB-SLAM3 tracking/BA backend into the ROS 2 node" OFF)
set(ORBSLAM3_DIR "$ENV{HOME}/vslam_ws/ORB_SLAM3" CACHE PATH "Path to compiled ORB_SLAM3 checkout")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

get_filename_component(SW_ORBSLAM3_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

add_executable(vslam_kr260_node
  src/vslam_kr260_node.cpp
  ${SW_ORBSLAM3_DIR}/fpga_vslam_driver.cpp
)

target_include_directories(vslam_kr260_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${SW_ORBSLAM3_DIR}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)
target_compile_definitions(vslam_kr260_node PRIVATE HAVE_OPENCV)

ament_target_dependencies(vslam_kr260_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  cv_bridge
  tf2_ros
  image_transport
)
target_link_libraries(vslam_kr260_node ${OpenCV_LIBS} ${CMAKE_DL_LIBS})

if(ENABLE_ORBSLAM3)
  target_compile_definitions(vslam_kr260_node PRIVATE ENABLE_ORBSLAM3 COMPILEDWITHC11)
  target_include_directories(vslam_kr260_node PRIVATE
    ${ORBSLAM3_DIR}
    ${ORBSLAM3_DIR}/include
    ${ORBSLAM3_DIR}/include/CameraModels
    ${ORBSLAM3_DIR}/Thirdparty/Sophus
  )
  target_link_libraries(vslam_kr260_node
    ${ORBSLAM3_DIR}/lib/libORB_SLAM3.so
    ${ORBSLAM3_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so
    ${ORBSLAM3_DIR}/Thirdparty/g2o/lib/libg2o.so
  )
endif()

install(TARGETS vslam_kr260_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
