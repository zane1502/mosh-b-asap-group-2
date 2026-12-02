// Which ros2_control hardware API this build uses.
#ifndef MOSH_B_HARDWARE__ROS2_CONTROL_COMPAT_HPP_
#define MOSH_B_HARDWARE__ROS2_CONTROL_COMPAT_HPP_

#if __has_include("hardware_interface/version.h")
#  include "hardware_interface/version.h"
#endif

#ifdef HARDWARE_INTERFACE_VERSION_GTE
#  define MOSH_B_RC_GTE(a, b, c) HARDWARE_INTERFACE_VERSION_GTE(a, b, c)
#else
#  define MOSH_B_RC_GTE(a, b, c) 0
#endif

#ifndef MOSH_B_HANDLE_API
#  if MOSH_B_RC_GTE(4, 40, 0)
#    define MOSH_B_HANDLE_API 1
#  else
#    define MOSH_B_HANDLE_API 0
#  endif
#endif

#if MOSH_B_RC_GTE(4, 34, 0)
#  define MOSH_B_PARAMS_INIT 1
#else
#  define MOSH_B_PARAMS_INIT 0
#endif

#endif  // MOSH_B_HARDWARE__ROS2_CONTROL_COMPAT_HPP_
