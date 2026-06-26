# CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(astra_cam)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(JPEG REQUIRED)

include_directories(${JPEG_INCLUDE_DIR})

# ---------------------------------------------------------------------------
# ThirdParty library paths.
#
# Architecture selection: x86_64 (Ubuntu desktop/laptop) vs aarch64 (Jetson
# Nano / other Arm64). The bundled ThirdParty libs ship per-arch subfolders;
# pick the right one from the host's CMAKE_SYSTEM_PROCESSOR.
# ---------------------------------------------------------------------------
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  message(STATUS "astra_cam: building for aarch64 (Arm64 / Jetson)")
  set(ARCH_OPENNI2 arm/Arm64)
  set(ARCH_D2C     arm-64)
  set(ARCH_UVC     arm-64)
  set(ARCH_OPENCV  arm-64)
else()  # x86_64
  message(STATUS "astra_cam: building for x86_64")
  set(ARCH_OPENNI2 linux/x64)
  set(ARCH_D2C     x64)
  set(ARCH_UVC     x64)
  set(ARCH_OPENCV  Linux)
endif()

set(TP ${PROJECT_SOURCE_DIR}/../ThirdParty)

# OpenNI2 (include dir is shared across arches)
set(OPENNI2_INCLUDE_DIR  ${TP}/OpenNI2/Include)
set(OPENNI2_LIBRARY_DIR  ${TP}/OpenNI2/${ARCH_OPENNI2})
set(OPENNI2_LIBS OpenNI2)

# OpenCV 4.2.0 (bundled). Headers live under .../include/opencv4 (so that
# #include "opencv2/..." resolves). We link the FULL ThirdParty .so paths (not
# bare names like "opencv_core") so the linker binds to the bundled 4.2.0
# (SONAME libopencv_*.so.4.2) instead of any system OpenCV in /usr/local/lib.
set(OpenCV_INCLUDE_DIRS  ${TP}/OpenCV420/${ARCH_OPENCV}/include/opencv4)
set(OpenCV_LIBRARY_DIR   ${TP}/OpenCV420/${ARCH_OPENCV}/lib)
set(OpenCV_LIBRARIES
  ${OpenCV_LIBRARY_DIR}/libopencv_core.so
  ${OpenCV_LIBRARY_DIR}/libopencv_imgproc.so
  ${OpenCV_LIBRARY_DIR}/libopencv_highgui.so
  ${OpenCV_LIBRARY_DIR}/libopencv_imgcodecs.so
)

# UVC-Swapper (include dir is shared across arches)
set(UVCSWAPPER_INCLUDE_DIR ${TP}/UvcSwapper/Include)
set(UVCSWAPPER_LIBRARY_DIR  ${TP}/UvcSwapper/${ARCH_UVC})
set(UVCSWAPPER_LIBS Uvc-Swapper)

# D2C (include dir is shared across arches)
set(D2C_INCLUDE_DIR ${TP}/d2c/Include)
set(D2C_LIBRARY_DIR ${TP}/d2c/lib/${ARCH_D2C})
set(D2C_LIBS d2c)

# Runtime library search path (RPATH). EVERY bundled library — OpenCV included —
# must resolve from ThirdParty at runtime, never from /usr/local/lib or other
# system OpenCV. This is baked into each executable's INSTALL_RPATH below.
set(THIRDPARTY_RPATH
  "${OpenCV_LIBRARY_DIR};${OPENNI2_LIBRARY_DIR};${UVCSWAPPER_LIBRARY_DIR};${D2C_LIBRARY_DIR}")

# Include directories (for headers)
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${OPENNI2_INCLUDE_DIR}
  ${UVCSWAPPER_INCLUDE_DIR}
  ${D2C_INCLUDE_DIR}
)

link_directories(
  ${OpenCV_LIBRARY_DIR}
  ${OPENNI2_LIBRARY_DIR}
  ${UVCSWAPPER_LIBRARY_DIR}
  ${D2C_LIBRARY_DIR}
)

# Shared camera/D2C sources used by both executables.
set(CAMERA_SOURCES
  include/Draw.cpp
  include/AstraProD2C.cpp
  include/AstraD2C.cpp
  include/d2cSwapper.cpp
)

# ---------------------------------------------------------------------------
# mjpeg_server  (was test8) -- clean Ctrl-C shutdown + MJPEG streaming
# ---------------------------------------------------------------------------
add_executable(mjpeg_server
  src/mjpeg_server.cpp
  ${CAMERA_SOURCES}
)
target_compile_features(mjpeg_server PUBLIC cxx_std_17)
target_link_libraries(mjpeg_server
  ${OpenCV_LIBRARIES}
  ${OPENNI2_LIBS}
  ${UVCSWAPPER_LIBS}
  ${D2C_LIBS}
  pthread
  ${JPEG_LIBRARIES}
)
set_target_properties(mjpeg_server PROPERTIES INSTALL_RPATH "${THIRDPARTY_RPATH}")
# NO cv_bridge / image_transport: they link the system OpenCV (in /usr/local/lib)
# which conflicts with the bundled ThirdParty OpenCV 4.2.0. mjpeg_server does not
# use cv_bridge in code anyway.
ament_target_dependencies(mjpeg_server rclcpp std_msgs sensor_msgs)

# ---------------------------------------------------------------------------
# ros2_server  (was test9) -- publishes feed_astra/rgb + feed_astra/depth
# Deliberately does NOT use cv_bridge (it drags in system OpenCV + libgdal +
# a mismatched libtiff, causing a runtime symbol lookup error on this machine).
# It converts cv::Mat -> sensor_msgs/Image by hand instead.
# ---------------------------------------------------------------------------
add_executable(ros2_server
  src/ros2_server.cpp
  ${CAMERA_SOURCES}
)
target_compile_features(ros2_server PUBLIC cxx_std_17)
target_link_libraries(ros2_server
  ${OpenCV_LIBRARIES}
  ${OPENNI2_LIBS}
  ${UVCSWAPPER_LIBS}
  ${D2C_LIBS}
  pthread
  ${JPEG_LIBRARIES}
)
set_target_properties(ros2_server PROPERTIES INSTALL_RPATH "${THIRDPARTY_RPATH}")
ament_target_dependencies(ros2_server rclcpp std_msgs sensor_msgs)

# Install targets
install(TARGETS
  mjpeg_server
  ros2_server
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files (only if they exist)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/launch)
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}/
    FILES_MATCHING PATTERN "*.py"
  )
endif()

# Install config files (only if they exist)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/config)
  install(DIRECTORY config
    DESTINATION share/${PROJECT_NAME}/
    FILES_MATCHING PATTERN "*.yaml"
  )
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
