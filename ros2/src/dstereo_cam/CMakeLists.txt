# RDK Stereo Camera ROS 2 package.
#
# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

cmake_minimum_required(VERSION 3.8)
project(dstereo_cam)

# config.c expands the SDK's GNU C preset macros; dstereo_cam_node.cpp uses C++17.
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ROS 2 build system and message/TF interfaces used by dstereo_cam_node.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
# Optional: the stamp-sync observer needs the Livox ROS driver; environments
# without it still build the camera node itself. 可选依赖：戳同步观察节点需要
# Livox ROS 驱动；没有它的环境仍可构建相机节点。
find_package(livox_ros_driver2 QUIET)

# libdstereocam does not export a CMake package configuration, so locate its library
# and public header independently. A checkout build finds the sibling core header.
# Standalone builds can use DSC_ROOT/include for headers, while the library must
# be in a default linker search path or supplied through the DSC_LIBRARY cache
# variable; DSC_INCLUDE_DIR may likewise override header discovery.
find_library(DSC_LIBRARY NAMES dstereocam)
find_path(DSC_INCLUDE_DIR NAMES dstereo_cam.h
  HINTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../core/include"
        "$ENV{DSC_ROOT}/include")

if(NOT DSC_LIBRARY)
  message(FATAL_ERROR "libdstereocam not found; configure with -DDSC_LIBRARY=/path/to/libdstereocam.so")
endif()
if(NOT DSC_INCLUDE_DIR)
  message(FATAL_ERROR "dstereo_cam.h not found; build from the SDK checkout or pass -DDSC_INCLUDE_DIR=")
endif()
if(NOT EXISTS "${DSC_INCLUDE_DIR}/dstereo_cam_define.h")
  message(FATAL_ERROR "dstereo_cam_define.h not found next to dstereo_cam.h")
endif()

# Build the C++ node together with the small GNU C preset bridge.
add_executable(dstereo_cam_node src/dstereo_cam_node.cpp src/config.c)
target_include_directories(dstereo_cam_node PRIVATE ${DSC_INCLUDE_DIR})
target_link_libraries(dstereo_cam_node ${DSC_LIBRARY})
ament_target_dependencies(dstereo_cam_node
  rclcpp sensor_msgs geometry_msgs builtin_interfaces tf2_ros)

# Optional TurboJPEG for the compressed-image publisher: present on X5-class
# sysroots, absent on others - a build without it logs a warning and disables
# the feature (compressed_enable then degrades to off at runtime).
# 压缩图发布的可选依赖 TurboJPEG：X5 类 sysroot 有、其它平台可能没有——没有时
# 配置期告警并禁用该特性（compressed_enable 运行时降级为关闭）。
find_path(TURBOJPEG_INCLUDE_DIR turbojpeg.h)
find_library(TURBOJPEG_LIBRARY NAMES turbojpeg)
if(TURBOJPEG_INCLUDE_DIR AND TURBOJPEG_LIBRARY)
  message(STATUS "turbojpeg found: ${TURBOJPEG_LIBRARY} (compressed publish enabled)")
  target_include_directories(dstereo_cam_node PRIVATE ${TURBOJPEG_INCLUDE_DIR})
  target_link_libraries(dstereo_cam_node ${TURBOJPEG_LIBRARY})
  target_compile_definitions(dstereo_cam_node PRIVATE DSC_HAVE_TURBOJPEG=1)
else()
  message(WARNING "turbojpeg not found; compressed publish disabled in this build")
endif()

# Stamp-sync observer: ApproximateTime-syncs the camera image stream against
# the Livox LiDAR CustomMsg stream and prints the stamp delta of every pair.
# Built only when the Livox driver package is present (B2).
# 时间戳同步观察节点：ApproximateTime 同步图像与雷达流，逐对打印戳差。
# 仅在存在 Livox 驱动包时构建（B2）。
if(livox_ros_driver2_FOUND)
  add_executable(sync_check_node src/sync_check_node.cpp)
  ament_target_dependencies(sync_check_node
    rclcpp sensor_msgs message_filters livox_ros_driver2)
  install(TARGETS sync_check_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
else()
  message(STATUS "livox_ros_driver2 not found; sync_check_node will not be built")
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
          PATTERN "sync_check.launch.py" EXCLUDE)
endif()

# Install the executable where ros2 run expects package executables.
install(TARGETS dstereo_cam_node DESTINATION lib/${PROJECT_NAME})

# Ship the SDK runtime library into <prefix>/lib as well (livox does the same
# with install(FILES ... DESTINATION lib)): sourcing install/setup.bash runs the
# package ament hook (ld_library_path_lib.dsv) that prepends <prefix>/lib to
# LD_LIBRARY_PATH, so run scripts no longer need a hand-written
# LD_LIBRARY_PATH export to make the deployed .so win over the system copy.
# The node's DT_NEEDED records SONAME libdstereocam.so.0, so next to the
# versioned file we must also (re)create the .so.0 symlink the loader asks for;
# the bare .so link keeps manual linking working.
# 把 SDK 运行库一并装进 <prefix>/lib（与 livox 包 install(FILES) 的做法一致）：
# source install/setup.bash 时包自带的 ament 钩子（ld_library_path_lib.dsv）会把
# <prefix>/lib 前置进 LD_LIBRARY_PATH，运行脚本无需再手写 LD_LIBRARY_PATH export，
# 部署的 .so 就会优先于系统旧库。节点 DT_NEEDED 里的 SONAME 是 libdstereocam.so.0，
# 因此带版本号的 .so 之外还要（重）建 loader 查找的 .so.0 软链；裸 .so 软链留作手工链接。
get_filename_component(_dsc_so_real "${DSC_LIBRARY}" REALPATH)
get_filename_component(_dsc_so_name "${_dsc_so_real}" NAME)
set(_dsc_so_link_code "
  execute_process(COMMAND \"\${CMAKE_COMMAND}\" -E rm -f
    \"\${CMAKE_INSTALL_PREFIX}/lib/libdstereocam.so.0\"
    \"\${CMAKE_INSTALL_PREFIX}/lib/libdstereocam.so\")
  execute_process(COMMAND \"\${CMAKE_COMMAND}\" -E create_symlink
    ${_dsc_so_name} \"\${CMAKE_INSTALL_PREFIX}/lib/libdstereocam.so.0\")
  execute_process(COMMAND \"\${CMAKE_COMMAND}\" -E create_symlink
    libdstereocam.so.0 \"\${CMAKE_INSTALL_PREFIX}/lib/libdstereocam.so\")
")
install(FILES "${_dsc_so_real}" DESTINATION lib)
install(CODE ${_dsc_so_link_code})

ament_package()
