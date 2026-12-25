# Shared OpenCV 4.14 configuration for packages that consume cv_bridge or vision models.
#
# The ROS Jazzy binary cv_bridge is built against OpenCV 4.6.  Loading it in the
# same process as OpenCV 4.14 risks ABI conflicts, so point both CMake and the
# runtime loader at the matching 4.14 cv_bridge overlay.

set(OPENCV_414_PREFIX "$ENV{HOME}/.local/opencv-4.14" CACHE PATH
  "OpenCV 4.14 installation prefix")
set(OPENCV_414_CV_BRIDGE_PREFIX
  "$ENV{HOME}/.local/opencv414_bridge_ws/install"
  CACHE PATH
  "ROS cv_bridge overlay built against OpenCV 4.14")

set(OpenCV_DIR "${OPENCV_414_PREFIX}/lib/cmake/opencv4" CACHE PATH
  "OpenCV CMake package directory" FORCE)
set(cv_bridge_DIR
  "${OPENCV_414_CV_BRIDGE_PREFIX}/cv_bridge/share/cv_bridge/cmake"
  CACHE PATH
  "cv_bridge CMake package directory" FORCE)

if(NOT EXISTS "${OpenCV_DIR}/OpenCVConfig.cmake")
  message(FATAL_ERROR
    "OpenCV 4.14 was not found at ${OPENCV_414_PREFIX}. "
    "Set OPENCV_414_PREFIX to the installation prefix.")
endif()

if(NOT EXISTS "${cv_bridge_DIR}/cv_bridgeConfig.cmake")
  message(FATAL_ERROR
    "OpenCV 4.14 cv_bridge was not found under "
    "${OPENCV_414_CV_BRIDGE_PREFIX}. "
    "Set OPENCV_414_CV_BRIDGE_PREFIX to the matching overlay.")
endif()

list(PREPEND CMAKE_PREFIX_PATH "${OPENCV_414_PREFIX}")

set(OPENCV_414_RUNTIME_PATH
  "${OPENCV_414_CV_BRIDGE_PREFIX}/cv_bridge/lib;${OPENCV_414_PREFIX}/lib")
set(OPENCV_414_LINK_OPTIONS "-Wl,--disable-new-dtags")
set(CMAKE_BUILD_RPATH "${OPENCV_414_RUNTIME_PATH}" ${CMAKE_BUILD_RPATH})
set(CMAKE_INSTALL_RPATH "${OPENCV_414_RUNTIME_PATH}" ${CMAKE_INSTALL_RPATH})
