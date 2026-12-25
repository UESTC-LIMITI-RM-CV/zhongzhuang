CMAKE_MINIMUM_REQUIRED(VERSION 3.12)
project(reference_auto_aim)
SET(exe_name reference-aim)
set(CMAKE_CXX_STANDARD 20)

find_package(ament_cmake REQUIRED)
find_program(CCACHE_PROGRAM ccache)

if(CCACHE_PROGRAM)
    set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE "${CCACHE_PROGRAM}")
endif()

add_compile_definitions(PROJECT_DIR="${PROJECT_SOURCE_DIR}")

set(INFERENCE_BACKEND "TRT" CACHE STRING "Select inference backend: ONNX Runtime, TRT, AXCL")
set(ONNXRUNTIME_ROOT
    "/opt/ros/jazzy/opt/onnxruntime_vendor"
    CACHE PATH "ONNX Runtime installation root")

set_property(CACHE INFERENCE_BACKEND PROPERTY STRINGS ONNX TRT AXCL)

# option(USE_HIKCAM "Build with HikCAM Lib" ON)
# Panda 固定使用海康相机，覆盖旧缓存中的关闭设置。
set(USE_HIKCAM ON CACHE BOOL "Build with HikCAM Lib" FORCE)

# 给现有相机构建代码提供 SDK 默认路径。
if("$ENV{MVS_PATH}" STREQUAL "")
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        set(ENV{MVS_PATH} "/opt/MVS/lib/aarch64")
    else()
        set(ENV{MVS_PATH} "/opt/MVS/lib/64")
    endif()
endif()

# ROS 接入：物理串口由外部通信节点负责，原 UART 源码保留。
set(USE_RMCVSERIAL OFF)
set(USE_ROS2 ON)
add_compile_definitions(USE_ROS2=1)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)

add_compile_options(-Wall -Werror=return-type -Wno-unused-variable)

if(CMAKE_BUILD_TYPE STREQUAL Release)
    add_compile_options(-O3 -flto -march=native)

# add_compile_options(-O3 -flto -march=native -g -fsanitize=address)
elseif(CMAKE_BUILD_TYPE STREQUAL RelWithDebInfo)
    add_compile_options(-O3 -flto -march=native -g)
elseif(CMAKE_BUILD_TYPE STREQUAL MinSizeRel)
    add_compile_options(-Os -flto -march=native)
else()
    add_compile_options(-O0 -g)
endif()
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)
if(TARGET opencv_freetype)
    add_compile_definitions(AUTO_AIM_DEBUG_CJK=1)
endif()
find_package(Eigen3 REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIR})

include_directories(src)
add_executable(${exe_name} src/main.cpp)

# 1. 设置编译标志
# target_compile_options(auto-aim PRIVATE -fsanitize=address -fno-omit-frame-pointer)

# 2. 设置链接标志 (关键！这一步告诉链接器去链接 libasan)
# target_link_options(auto-aim PRIVATE -fsanitize=address)
include_directories(src/common)
include_directories(src/entrystage)
include_directories(src/sensor)
include_directories(src/detect)
include_directories(src/predict)
include_directories(src/timedserial)
include_directories(src/planner)
include_directories(src/mathutils)

add_subdirectory(src/common)
add_subdirectory(src/entrystage)
add_subdirectory(src/detect)
add_subdirectory(src/predict)
add_subdirectory(src/sensor)
add_subdirectory(src/timedserial)
add_subdirectory(src/communication)
add_subdirectory(src/planner)
add_subdirectory(src/mathutils)

target_link_libraries(${exe_name} common)
target_link_libraries(${exe_name} entrystage)
target_link_libraries(${exe_name} detect)
target_link_libraries(${exe_name} predict)
target_link_libraries(${exe_name} sensor)
target_link_libraries(${exe_name} timedserial)
target_link_libraries(${exe_name} communication)
target_link_libraries(${exe_name} planner)
target_link_libraries(${exe_name} mathutils)

# 将程序安装到 ROS 能找到的位置。
add_executable(angle-report tools/render_angle_report.cpp)
install(TARGETS ${exe_name} angle-report
    DESTINATION lib/${PROJECT_NAME}
)

# 安装配置、模型参数和 launch。
install(DIRECTORY asset config launch
    DESTINATION share/${PROJECT_NAME}
)

# 安装后的程序仍能找到本机推理库和相机库。
if(INFERENCE_BACKEND STREQUAL "ONNX")
    set_property(TARGET ${exe_name} APPEND PROPERTY
        INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib")
endif()

if(USE_HIKCAM)
    set_property(TARGET ${exe_name} APPEND PROPERTY
        INSTALL_RPATH "$ENV{MVS_PATH}")
endif()
foreach(opencv_library IN LISTS OpenCV_LIBS)
    if(IS_ABSOLUTE "${opencv_library}")
        get_filename_component(opencv_library_dir "${opencv_library}" DIRECTORY)
        set_property(TARGET ${exe_name} APPEND PROPERTY
            INSTALL_RPATH "${opencv_library_dir}")
    endif()
endforeach()
if(OpenCV_DIR)
    get_filename_component(OPENCV_PREFIX "${OpenCV_DIR}/../../.." ABSOLUTE)
    set_property(TARGET ${exe_name} APPEND PROPERTY
        INSTALL_RPATH "${OPENCV_PREFIX}/lib")
endif()
ament_package()
