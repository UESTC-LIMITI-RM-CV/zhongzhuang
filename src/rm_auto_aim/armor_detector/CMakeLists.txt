cmake_minimum_required(VERSION 3.10)
project(armor_detector)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

## 0526.onnx 是 YOLO-pose 风格，输出直接回归 4 个角点，需要 C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 源码含中文注释，MSVC 默认按 GBK 读会乱码甚至吞掉换行，统一按 UTF-8 处理
if(MSVC)
  add_compile_options(/utf-8)
endif()

include("${CMAKE_CURRENT_LIST_DIR}/../../../cmake/OpenCV414.cmake")

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV 4.14 REQUIRED)

# Prefer an installed ros-jazzy-onnxruntime-vendor. For this laptop workspace,
# fall back to the local extracted vendor dependency so no system install is needed.
find_package(onnxruntime_vendor QUIET)
if(NOT onnxruntime_vendor_FOUND)
  list(PREPEND CMAKE_PREFIX_PATH
    "${CMAKE_CURRENT_LIST_DIR}/../../../../_deps/onnxruntime_vendor/opt/ros/jazzy")
  find_package(onnxruntime_vendor REQUIRED)
endif()

# Optional OpenVINO GPU path. The local dependency mirrors the ONNX Runtime
# fallback so the workspace does not require a system-wide OpenVINO install.
find_package(OpenVINO QUIET COMPONENTS Runtime ONNX)
if(NOT OpenVINO_FOUND)
  find_package(OpenVINO QUIET CONFIG COMPONENTS Runtime ONNX
    PATHS "${CMAKE_CURRENT_LIST_DIR}/../../../../_deps/openvino/cmake"
    NO_DEFAULT_PATH)
endif()

find_path(TENSORRT_INCLUDE_DIR NAMES NvInfer.h)
find_library(TENSORRT_LIBRARY NAMES nvinfer)
find_path(CUDA_INCLUDE_DIR NAMES cuda_runtime_api.h
  HINTS /usr/local/cuda/include /usr/local/cuda/targets/sbsa-linux/include)
find_library(CUDART_LIBRARY NAMES cudart
  HINTS /usr/local/cuda/lib64 /usr/local/cuda/targets/sbsa-linux/lib)

set(ARMOR_TENSORRT_CUDA_SRC "")
if(TENSORRT_INCLUDE_DIR AND TENSORRT_LIBRARY AND CUDA_INCLUDE_DIR AND CUDART_LIBRARY)
  find_program(CUDA_NVCC_EXECUTABLE nvcc
    HINTS /usr/local/cuda/bin /usr/local/cuda-13.2/bin)
  include(CheckLanguage)
  if(CUDA_NVCC_EXECUTABLE)
    set(CMAKE_CUDA_COMPILER "${CUDA_NVCC_EXECUTABLE}" CACHE FILEPATH "" FORCE)
  endif()
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    set(CMAKE_CUDA_ARCHITECTURES 87)
    enable_language(CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    set(ARMOR_TENSORRT_CUDA_SRC src/tensorrt_preprocess.cu)
  endif()
endif()

ament_auto_find_build_dependencies()

#############################
## 可选的海康 MVS SDK 直取  ##
#############################
option(ARMOR_DETECTOR_WITH_CAMERA "Enable direct HIKROBOT MVS grabbing (image bypasses ROS)" ON)

set(MVS_ROOT "/opt/MVS" CACHE PATH "HIKROBOT MVS SDK installation directory")
find_path(MVS_INCLUDE_DIR
  NAMES MvCameraControl.h
  HINTS "${MVS_ROOT}/include" "/opt/MVS/include"
)
find_library(MVS_LIBRARY
  NAMES MvCameraControl
  HINTS
    "${MVS_ROOT}/lib/64"
    "${MVS_ROOT}/lib/aarch64"
    "${MVS_ROOT}/lib/arm64"
    "/opt/MVS/lib/64"
    "/opt/MVS/lib/aarch64"
    "/opt/MVS/lib/arm64"
)

if(ARMOR_DETECTOR_WITH_CAMERA AND MVS_INCLUDE_DIR AND MVS_LIBRARY)
  set(ARMOR_CAMERA_SRC src/hik_grabber.cpp)
  message(STATUS "armor_detector: HIK MVS SDK found, direct camera mode enabled")
else()
  set(ARMOR_CAMERA_SRC src/hik_grabber_stub.cpp)
  message(STATUS "armor_detector: HIK MVS SDK NOT found, camera mode disabled (topic mode only)")
endif()

###########
## Build ##
###########
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/armor_core.cpp
  src/detector_node.cpp
  src/pnp_solver_node.cpp
  ${ARMOR_CAMERA_SRC}
  ${ARMOR_TENSORRT_CUDA_SRC}
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS} onnxruntime::onnxruntime)
target_link_options(${PROJECT_NAME} PRIVATE "${OPENCV_414_LINK_OPTIONS}")

if(ARMOR_TENSORRT_CUDA_SRC)
  target_compile_definitions(${PROJECT_NAME} PRIVATE ARMOR_DETECTOR_HAS_TENSORRT=1)
  target_include_directories(${PROJECT_NAME} PRIVATE
    "${TENSORRT_INCLUDE_DIR}"
    "${CUDA_INCLUDE_DIR}"
  )
  target_link_libraries(${PROJECT_NAME} "${TENSORRT_LIBRARY}" "${CUDART_LIBRARY}")
  message(STATUS "armor_detector: TensorRT backend enabled")
else()
  message(STATUS "armor_detector: TensorRT backend disabled")
endif()

if(OpenVINO_FOUND AND TARGET openvino::runtime AND TARGET openvino::frontend::onnx)
  target_compile_definitions(${PROJECT_NAME} PRIVATE ARMOR_DETECTOR_HAS_OPENVINO=1)
  target_link_libraries(${PROJECT_NAME} openvino::runtime openvino::frontend::onnx)
  get_filename_component(OPENVINO_RUNTIME_DIR "${OpenVINO_DIR}/../libs" ABSOLUTE)
  message(STATUS "armor_detector: OpenVINO GPU backend enabled (${OpenVINO_VERSION})")
else()
  set(OPENVINO_RUNTIME_DIR "")
  message(STATUS "armor_detector: OpenVINO not found, GPU backend disabled")
endif()

if(ARMOR_CAMERA_SRC STREQUAL "src/hik_grabber.cpp")
  get_filename_component(MVS_LIBRARY_DIR "${MVS_LIBRARY}" DIRECTORY)
  target_include_directories(${PROJECT_NAME} PRIVATE "${MVS_INCLUDE_DIR}")
  target_link_libraries(${PROJECT_NAME} "${MVS_LIBRARY}")
  set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_RPATH
      "${MVS_LIBRARY_DIR};${OPENCV_414_RUNTIME_PATH};${onnxruntime_vendor_LIBRARY_DIRS};${OPENVINO_RUNTIME_DIR}"
    INSTALL_RPATH
      "${MVS_LIBRARY_DIR};${OPENCV_414_RUNTIME_PATH};${onnxruntime_vendor_LIBRARY_DIRS};${OPENVINO_RUNTIME_DIR}"
  )
else()
  set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_RPATH "${OPENCV_414_RUNTIME_PATH};${OPENVINO_RUNTIME_DIR}"
    INSTALL_RPATH "${OPENCV_414_RUNTIME_PATH};${OPENVINO_RUNTIME_DIR}"
  )
endif()

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_auto_aim::ArmorDetectorNode
  EXECUTABLE armor_detector_node
)

# PnP 解算独立节点（订阅 /detector/armors_raw，发 /detector/armors）
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_auto_aim::PnpSolverNode
  EXECUTABLE pnp_solver_node
)

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  model
  config
  launch
)
