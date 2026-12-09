cmake_minimum_required(VERSION 3.20)
project(passive_stereo_capture CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/CMakeModules)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra> -O3)
endif()

# ---- ROS 2 packages -------------------------------------------------------
find_package(ament_cmake    REQUIRED)
find_package(rclcpp         REQUIRED)
find_package(rclcpp_components REQUIRED)
# Standalone generated C headers (c_library_v2), no MAVROS/libmavconn dependency.
find_path(MAVLINK_INCLUDE_DIR ardupilotmega/mavlink.h
  HINTS ENV MAVLINK_INCLUDE_DIR
  PATH_SUFFIXES mavlink/v2.0 mavlink c_library_v2)
if(NOT MAVLINK_INCLUDE_DIR)
  message(FATAL_ERROR "MAVLink C headers missing: set MAVLINK_INCLUDE_DIR to c_library_v2")
endif()
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(sensor_msgs    REQUIRED)
find_package(geometry_msgs  REQUIRED)
find_package(nav_msgs       REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs       REQUIRED)
find_package(tf2            REQUIRED)
find_package(tf2_ros        REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ---- OpenCV ---------------------------------------------------------------
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)

# Native CUDA preprocessing does not require CUDA-enabled OpenCV.
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(CMAKE_CUDA_ARCHITECTURES 87)
  else()
    set(CMAKE_CUDA_ARCHITECTURES 89)
  endif()
endif()
enable_language(CUDA)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
find_package(CUDAToolkit REQUIRED)

# ---- Retinify (GPU stereo depth) ------------------------------------------
find_package(retinify REQUIRED)
include(CheckCXXSourceCompiles)
unset(RETINIFY_HAS_DEVICE_INPUT CACHE)
set(CMAKE_REQUIRED_LIBRARIES retinify::retinify)
check_cxx_source_compiles("#include <retinify/retinify.hpp>
int main() { retinify::Pipeline p; auto s=p.ExecuteDevice(nullptr,0,nullptr,0,nullptr); auto done=p.Synchronize(); return s.IsOK() && done.IsOK(); }"
  RETINIFY_HAS_DEVICE_INPUT)
unset(CMAKE_REQUIRED_LIBRARIES)
if(NOT RETINIFY_HAS_DEVICE_INPUT)
  message(FATAL_ERROR "Retinify lacks ExecuteDevice/Synchronize. Build the device-input Retinify source and set retinify_DIR to that installation.")
endif()

# ---- Spinnaker SDK --------------------------------------------------------
if(NOT DEFINED SPINNAKER_ROOT)
  if(DEFINED ENV{SPINNAKER_ROOT})
    set(SPINNAKER_ROOT "$ENV{SPINNAKER_ROOT}")
  else()
    set(SPINNAKER_ROOT "/opt/spinnaker")
  endif()
endif()
if(NOT EXISTS "${SPINNAKER_ROOT}/include/Spinnaker.h")
  message(FATAL_ERROR "Spinnaker SDK not found at ${SPINNAKER_ROOT}")
endif()
add_library(Spinnaker::Spinnaker SHARED IMPORTED)
set_target_properties(Spinnaker::Spinnaker PROPERTIES
  IMPORTED_LOCATION "${SPINNAKER_ROOT}/lib/libSpinnaker.so"
  INTERFACE_INCLUDE_DIRECTORIES "${SPINNAKER_ROOT}/include"
)

# ---- ORB-SLAM3 ------------------------------------------------------------
if(NOT DEFINED ORB_SLAM3_ROOT)
  if(DEFINED ENV{ORB_SLAM3_ROOT})
    set(ORB_SLAM3_ROOT "$ENV{ORB_SLAM3_ROOT}")
  elseif(EXISTS "/home/jetson/ORB_SLAM3")
    set(ORB_SLAM3_ROOT "/home/jetson/ORB_SLAM3")
  else()
    set(ORB_SLAM3_ROOT "/home/daniel/ORB_SLAM3")
  endif()
endif()
if(NOT EXISTS "${ORB_SLAM3_ROOT}/include/System.h")
  message(FATAL_ERROR "ORB-SLAM3 not found at ${ORB_SLAM3_ROOT}")
endif()

# Find Eigen3 and Sophus (required by ORB-SLAM3)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Sophus QUIET)
if(NOT Sophus_FOUND)
  # Fallback: use ORB-SLAM3 bundled Thirdparty
  set(SOPHUS_INCLUDE "${ORB_SLAM3_ROOT}/Thirdparty/Sophus")
  message(STATUS "Sophus not found via find_package; using ${SOPHUS_INCLUDE}")
else()
  set(SOPHUS_INCLUDE "")
endif()

add_library(ORB_SLAM3::ORB_SLAM3 SHARED IMPORTED)
set_target_properties(ORB_SLAM3::ORB_SLAM3 PROPERTIES
  IMPORTED_LOCATION "${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so"
  INTERFACE_INCLUDE_DIRECTORIES
    "${ORB_SLAM3_ROOT}/include;${ORB_SLAM3_ROOT}/include/CameraModels;${SOPHUS_INCLUDE}"
)

# ---- libgpiod (for hardware trigger) -------------------------------------
find_package(PkgConfig QUIET)
pkg_check_modules(GPIOD QUIET libgpiod)
if(NOT GPIOD_FOUND)
  find_library(GPIOD_LIB NAMES gpiod HINTS /usr/lib /usr/local/lib)
  if(GPIOD_LIB)
    set(GPIOD_LIBRARIES ${GPIOD_LIB})
    set(GPIOD_FOUND TRUE)
  endif()
endif()

if(GPIOD_FOUND)
  message(STATUS "libgpiod found: ${GPIOD_LIBRARIES}")
  add_compile_definitions(HAVE_GPIOD=1)
else()
  message(WARNING "libgpiod not found on host system (will be active on Jetson if installed). Building without direct GPIO hardware trigger support.")
endif()

# ---- Sources --------------------------------------------------------------
set(SOURCES
  src/gpu_image_processor.cu
  src/stereo_calib.cpp
  src/gpio_trigger.cpp
  src/pwm_trigger.cpp
  src/camera_color_profile.cpp
  src/spinnaker_grabber.cpp
  src/slam_worker.cpp
  src/mavlink_worker.cpp
  src/mavlink_ekf.cpp
  src/mavlink_transport.cpp
  src/disparity_worker.cpp
  src/preview_worker.cpp
  src/raw_snapshot.cpp
  src/raw_sensor_recorder.cpp
  src/raw_sensor_files.cpp
  src/passive_stereo_node.cpp
)

add_library(passive_stereo_component SHARED ${SOURCES})
target_include_directories(passive_stereo_component SYSTEM PUBLIC ${MAVLINK_INCLUDE_DIR})
target_link_libraries(passive_stereo_component Threads::Threads)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(passive_stereo_component PRIVATE -Wl,-z,now)
endif()

target_include_directories(passive_stereo_component
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${ORB_SLAM3_ROOT}
    ${ORB_SLAM3_ROOT}/include
    ${ORB_SLAM3_ROOT}/include/CameraModels
    ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
    ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2
    ${ORB_SLAM3_ROOT}/Thirdparty/g2o
    ${OpenCV_INCLUDE_DIRS}
    ${GPIOD_INCLUDE_DIRS}
    /usr/local/cuda/include
)

ament_target_dependencies(passive_stereo_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_srvs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

find_package(CUDAToolkit REQUIRED)

target_link_libraries(passive_stereo_component
  Spinnaker::Spinnaker
  yaml-cpp
  ORB_SLAM3::ORB_SLAM3
  retinify::retinify
  CUDA::cudart
  ${GPIOD_LIBRARIES}
  ${OpenCV_LIBS}
  Eigen3::Eigen
)


# ── RPATH configuration ──────────────────────────────────────────────────
# Ensure installed binary finds non-system libraries:
# 1. ORB-SLAM3 and thirdparty libs (DBoW2, g2o)
# 2. Spinnaker SDK
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(RPATH_DIRS
  "$<TARGET_FILE_DIR:retinify::retinify>"
  "${ORB_SLAM3_ROOT}/lib"
  "${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib"
  "${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib"
  "${SPINNAKER_ROOT}/lib"
  "/usr/local/lib"
)

list(REMOVE_DUPLICATES RPATH_DIRS)
message(STATUS "passive_stereo_capture RPATH_DIRS: ${RPATH_DIRS}")

set_target_properties(passive_stereo_component PROPERTIES
  INSTALL_RPATH "${RPATH_DIRS}"
  BUILD_WITH_INSTALL_RPATH TRUE
)

rclcpp_components_register_nodes(passive_stereo_component
  "passive_stereo_capture::PassiveStereoNode")

add_executable(passive_stereo_node src/main.cpp)
target_link_libraries(passive_stereo_node passive_stereo_component)
set_target_properties(passive_stereo_node PROPERTIES INSTALL_RPATH "\$ORIGIN/..")

# ---- Install --------------------------------------------------------------
install(TARGETS passive_stereo_component LIBRARY DESTINATION lib)
install(TARGETS passive_stereo_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch  DESTINATION share/${PROJECT_NAME})


option(PASSIVE_GPU_VALIDATION "Build preprocessing regression tests" OFF)
if(PASSIVE_GPU_VALIDATION)
  enable_testing()
  add_executable(camera_color_profile_test validation/camera_color_profile_test.cpp src/camera_color_profile.cpp)
  target_include_directories(camera_color_profile_test PRIVATE include)
  target_link_libraries(camera_color_profile_test yaml-cpp)
  add_test(NAME camera_color_profiles COMMAND camera_color_profile_test ${CMAKE_CURRENT_SOURCE_DIR}/config/color)
  add_executable(gpu_preprocessing_test validation/gpu_preprocessing_test.cpp src/gpu_image_processor.cu)
  target_include_directories(gpu_preprocessing_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(gpu_preprocessing_test CUDA::cudart ${OpenCV_LIBS})
  add_test(NAME gpu_preprocessing COMMAND gpu_preprocessing_test)
  set_tests_properties(gpu_preprocessing PROPERTIES SKIP_RETURN_CODE 77)
  add_executable(stereo_pairing_test validation/stereo_pairing_test.cpp)
  target_include_directories(stereo_pairing_test PRIVATE include)
  add_test(NAME stereo_pairing COMMAND stereo_pairing_test)
  add_executable(retinify_device_input_test validation/retinify_device_input_test.cpp)
  target_link_libraries(retinify_device_input_test retinify::retinify CUDA::cudart)
  add_test(NAME retinify_device_input COMMAND retinify_device_input_test)
  set_tests_properties(retinify_device_input PROPERTIES SKIP_RETURN_CODE 77)
  add_executable(raw_bayer_test validation/raw_bayer_test.cpp src/raw_sensor_files.cpp src/raw_snapshot.cpp)
  target_include_directories(raw_bayer_test PRIVATE include src ${OpenCV_INCLUDE_DIRS})
  ament_target_dependencies(raw_bayer_test rclcpp sensor_msgs)
  target_link_libraries(raw_bayer_test ${OpenCV_LIBS})
  add_test(NAME raw_bayer_roundtrip COMMAND raw_bayer_test)
  add_executable(packed_preview_test validation/packed_preview_test.cpp)
  target_include_directories(packed_preview_test PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(packed_preview_test Spinnaker::Spinnaker ${OpenCV_LIBS})
  add_test(NAME cpu_packed_preview COMMAND packed_preview_test)
endif()

ament_package()
