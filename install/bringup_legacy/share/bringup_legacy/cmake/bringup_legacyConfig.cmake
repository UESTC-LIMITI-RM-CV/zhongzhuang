# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_bringup_legacy_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED bringup_legacy_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(bringup_legacy_FOUND FALSE)
  elseif(NOT bringup_legacy_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(bringup_legacy_FOUND FALSE)
  endif()
  return()
endif()
set(_bringup_legacy_CONFIG_INCLUDED TRUE)

# output package information
if(NOT bringup_legacy_FIND_QUIETLY)
  message(STATUS "Found bringup_legacy: 0.0.0 (${bringup_legacy_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'bringup_legacy' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT bringup_legacy_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(bringup_legacy_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${bringup_legacy_DIR}/${_extra}")
endforeach()
