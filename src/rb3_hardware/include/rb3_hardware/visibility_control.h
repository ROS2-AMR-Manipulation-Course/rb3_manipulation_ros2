#ifndef RB3_HARDWARE__VISIBILITY_CONTROL_H_
#define RB3_HARDWARE__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define RB3_HARDWARE_EXPORT __attribute__ ((dllexport))
    #define RB3_HARDWARE_IMPORT __attribute__ ((dllimport))
  #else
    #define RB3_HARDWARE_EXPORT __declspec(dllexport)
    #define RB3_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef RB3_HARDWARE_BUILDING_LIBRARY
    #define RB3_HARDWARE_PUBLIC RB3_HARDWARE_EXPORT
  #else
    #define RB3_HARDWARE_PUBLIC RB3_HARDWARE_IMPORT
  #endif
  #define RB3_HARDWARE_PUBLIC_TYPE RB3_HARDWARE_PUBLIC
  #define RB3_HARDWARE_LOCAL
#else
  #define RB3_HARDWARE_EXPORT __attribute__ ((visibility("default")))
  #define RB3_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define RB3_HARDWARE_PUBLIC __attribute__ ((visibility("default")))
    #define RB3_HARDWARE_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define RB3_HARDWARE_PUBLIC
    #define RB3_HARDWARE_LOCAL
  #endif
  #define RB3_HARDWARE_PUBLIC_TYPE
#endif

#endif  // RB3_HARDWARE__VISIBILITY_CONTROL_H_
