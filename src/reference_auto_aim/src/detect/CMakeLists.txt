cmake_minimum_required(VERSION 3.15)

set(CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR})

# 检查是否从父项目传入了选项
if(NOT DEFINED INFERENCE_BACKEND)
    message(FATAL_ERROR "INFERENCE_BACKEND must be defined in the parent project")
endif()

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIR})
if(INFERENCE_BACKEND STREQUAL "TRT")
    find_package(CUDA REQUIRED)
    include_directories(${CUDA_INCLUDE_DIRS})
    aux_source_directory(TensorRT trt_src)
    
    add_library(detect OBJECT preprocess_submodule.cpp corner_refine_submodule.cpp detect_submodule.cpp armor_corner_optimizer.cpp ${trt_src})
    
    if(DEFINED ENV{TRT_PATH})
        FILE(GLOB TRT_LIBS "$ENV{TRT_PATH}/lib/libnv*.so")
        target_include_directories(detect PRIVATE $ENV{TRT_PATH}/include)
        target_link_directories(detect PRIVATE $ENV{TRT_PATH}/lib)
    else()
        FILE(GLOB TRT_LIBS "/usr/lib/aarch64-linux-gnu/libnv*.so")
    endif()
    
    target_link_libraries(detect ${OpenCV_LIBS} ${CUDA_LIBRARIES} ${TRT_LIBS})
    target_compile_definitions(detect PRIVATE INFERENCE_BACKEND_TYPE=2)

elseif(INFERENCE_BACKEND STREQUAL "ONNX")
    # [本地化-ONNX Runtime] 使用本机 ROS Jazzy 提供的 CPU 版 ONNX Runtime；
    # 不再依赖 AMD ROCm/MIGraphX，也不要求安装 TensorRT。
    # ros-jazzy-onnxruntime-vendor 1.24.3 的导出文件误指向 lib64，实际库位于 lib，
    # 因此直接查找真实文件，避免修改 /opt/ros 下的系统安装。
    # set(ONNXRUNTIME_ROOT "/opt/ros/jazzy/opt/onnxruntime_vendor" CACHE PATH
    #     "ONNX Runtime installation root")
    if(NOT ONNXRUNTIME_ROOT)
        message(FATAL_ERROR "ONNXRUNTIME_ROOT must be defined by the parent project")
    endif()
    find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
        PATHS "${ONNXRUNTIME_ROOT}/include" REQUIRED NO_DEFAULT_PATH)
    set(ONNXRUNTIME_LIBRARY
        "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so.1.24.3"
        CACHE FILEPATH "ONNX Runtime shared library" FORCE)
    if(NOT EXISTS "${ONNXRUNTIME_LIBRARY}")
        message(FATAL_ERROR "ONNX Runtime library does not exist: ${ONNXRUNTIME_LIBRARY}")
    endif()
    aux_source_directory(ONNX onnx_src)

    add_library(detect OBJECT preprocess_submodule.cpp corner_refine_submodule.cpp detect_submodule.cpp armor_corner_optimizer.cpp ${onnx_src})

    target_include_directories(detect PRIVATE "${ONNXRUNTIME_INCLUDE_DIR}")
    target_link_libraries(detect ${OpenCV_LIBS} "${ONNXRUNTIME_LIBRARY}")
    target_compile_definitions(detect PRIVATE INFERENCE_BACKEND_TYPE=1)

elseif(INFERENCE_BACKEND STREQUAL "AXCL")
    include_directories(/soc/include)
    aux_source_directory(AXCL axcl_src)

    add_library(detect OBJECT preprocess_submodule.cpp corner_refine_submodule.cpp detect_submodule.cpp armor_corner_optimizer.cpp ${axcl_src})

    target_link_libraries(detect ${OpenCV_LIBS} ax_interpreter ax_sys ax_ivps ax_engine)
    target_link_directories(detect PUBLIC /soc/lib)
    target_compile_definitions(detect PRIVATE INFERENCE_BACKEND_TYPE=3)

else()
    message(FATAL_ERROR "Invalid inference backend selected")
endif()
