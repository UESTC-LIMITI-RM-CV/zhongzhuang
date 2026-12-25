# Install script for directory: /home/amov/workspace/version_better/version2/src/reference_auto_aim

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/amov/workspace/version_better/version2/install/reference_auto_aim")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim")
    file(RPATH_CHECK
         FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim"
         RPATH "/opt/MVS/lib/aarch64:/home/amov/.local/opencv-4.14/lib")
  endif()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim" TYPE EXECUTABLE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/reference-aim")
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim")
    file(RPATH_CHANGE
         FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim"
         OLD_RPATH "/opt/MVS/lib/aarch64:/opt/ros/jazzy/lib:/home/amov/workspace/ros2/install/interface/lib:/home/amov/.local/opencv-4.14/lib:"
         NEW_RPATH "/opt/MVS/lib/aarch64:/home/amov/.local/opencv-4.14/lib")
    if(CMAKE_INSTALL_DO_STRIP)
      execute_process(COMMAND "/usr/bin/strip" "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/reference-aim")
    endif()
  endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/CMakeFiles/reference-aim.dir/install-cxx-module-bmi-Release.cmake" OPTIONAL)
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report")
    file(RPATH_CHECK
         FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report"
         RPATH "")
  endif()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim" TYPE EXECUTABLE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/angle-report")
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report")
    if(CMAKE_INSTALL_DO_STRIP)
      execute_process(COMMAND "/usr/bin/strip" "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/reference_auto_aim/angle-report")
    endif()
  endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/CMakeFiles/angle-report.dir/install-cxx-module-bmi-Release.cmake" OPTIONAL)
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE DIRECTORY FILES
    "/home/amov/workspace/version_better/version2/src/reference_auto_aim/asset"
    "/home/amov/workspace/version_better/version2/src/reference_auto_aim/config"
    "/home/amov/workspace/version_better/version2/src/reference_auto_aim/launch"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/package_run_dependencies" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_index/share/ament_index/resource_index/package_run_dependencies/reference_auto_aim")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/parent_prefix_path" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_index/share/ament_index/resource_index/parent_prefix_path/reference_auto_aim")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim/environment" TYPE FILE FILES "/opt/ros/jazzy/share/ament_cmake_core/cmake/environment_hooks/environment/ament_prefix_path.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim/environment" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/ament_prefix_path.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim/environment" TYPE FILE FILES "/opt/ros/jazzy/share/ament_cmake_core/cmake/environment_hooks/environment/path.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim/environment" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/path.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/local_setup.bash")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/local_setup.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/local_setup.zsh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/local_setup.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_environment_hooks/package.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/packages" TYPE FILE FILES "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_index/share/ament_index/resource_index/packages/reference_auto_aim")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim/cmake" TYPE FILE FILES
    "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_core/reference_auto_aimConfig.cmake"
    "/home/amov/workspace/version_better/version2/build/reference_auto_aim/ament_cmake_core/reference_auto_aimConfig-version.cmake"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/reference_auto_aim" TYPE FILE FILES "/home/amov/workspace/version_better/version2/src/reference_auto_aim/package.xml")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/common/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/entrystage/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/detect/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/predict/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/sensor/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/timedserial/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/communication/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/planner/cmake_install.cmake")
  include("/home/amov/workspace/version_better/version2/build/reference_auto_aim/src/mathutils/cmake_install.cmake")

endif()

if(CMAKE_INSTALL_COMPONENT)
  set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INSTALL_COMPONENT}.txt")
else()
  set(CMAKE_INSTALL_MANIFEST "install_manifest.txt")
endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
file(WRITE "/home/amov/workspace/version_better/version2/build/reference_auto_aim/${CMAKE_INSTALL_MANIFEST}"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
