#ifndef LEONARDO_HARDWARE__VISIBILITY_CONTROL_HPP_
#define LEONARDO_HARDWARE__VISIBILITY_CONTROL_HPP_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define LEONARDO_HARDWARE_EXPORT __attribute__((dllexport))
    #define LEONARDO_HARDWARE_IMPORT __attribute__((dllimport))
  #else
    #define LEONARDO_HARDWARE_EXPORT __declspec(dllexport)
    #define LEONARDO_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef LEONARDO_HARDWARE_BUILDING_DLL
    #define LEONARDO_HARDWARE_PUBLIC LEONARDO_HARDWARE_EXPORT
  #else
    #define LEONARDO_HARDWARE_PUBLIC LEONARDO_HARDWARE_IMPORT
  #endif
  #define LEONARDO_HARDWARE_LOCAL
#else
  #define LEONARDO_HARDWARE_EXPORT __attribute__((visibility("default")))
  #define LEONARDO_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define LEONARDO_HARDWARE_PUBLIC __attribute__((visibility("default")))
    #define LEONARDO_HARDWARE_LOCAL __attribute__((visibility("hidden")))
  #else
    #define LEONARDO_HARDWARE_PUBLIC
    #define LEONARDO_HARDWARE_LOCAL
  #endif
#endif

#endif  // LEONARDO_HARDWARE__VISIBILITY_CONTROL_HPP_
