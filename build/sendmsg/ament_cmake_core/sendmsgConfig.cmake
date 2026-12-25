# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_sendmsg_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED sendmsg_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(sendmsg_FOUND FALSE)
  elseif(NOT sendmsg_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(sendmsg_FOUND FALSE)
  endif()
  return()
endif()
set(_sendmsg_CONFIG_INCLUDED TRUE)

# output package information
if(NOT sendmsg_FIND_QUIETLY)
  message(STATUS "Found sendmsg: 0.0.0 (${sendmsg_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'sendmsg' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT sendmsg_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(sendmsg_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${sendmsg_DIR}/${_extra}")
endforeach()
