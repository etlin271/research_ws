#ifndef DIFFDRIVE_TEENSY__VISIBILITY_CONTROL_H_
#define DIFFDRIVE_TEENSY__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define DIFFDRIVE_TEENSY_EXPORT __attribute__((dllexport))
#define DIFFDRIVE_TEENSY_IMPORT __attribute__((dllimport))
#else
#define DIFFDRIVE_TEENSY_EXPORT __declspec(dllexport)
#define DIFFDRIVE_TEENSY_IMPORT __declspec(dllimport)
#endif
#ifdef DIFFDRIVE_TEENSY_BUILDING_DLL
#define DIFFDRIVE_TEENSY_PUBLIC
#else
#define DIFFDRIVE_TEENSY_PUBLIC DIFFDRIVE_TEENSY_IMPORT
#endif
#define DIFFDRIVE_TEENSY_PUBLIC_TYPE DIFFDRIVE_TEENSY_PUBLIC
#define DIFFDRIVE_TEENSY_LOCAL
#else
#define DIFFDRIVE_TEENSY_EXPORT __attribute__((visibility("default")))
#define DIFFDRIVE_TEENSY_IMPORT
#if __GNUC__ >= 4
#define DIFFDRIVE_TEENSY_PUBLIC __attribute__((visibility("default")))
#define DIFFDRIVE_TEENSY_LOCAL __attribute__((visibility("hidden")))
#else
#define DIFFDRIVE_TEENSY_PUBLIC
#define DIFFDRIVE_TEENSY_LOCAL
#endif
#define DIFFDRIVE_TEENSY_PUBLIC_TYPE
#endif

#endif  // DIFFDRIVE_TEENSY__VISIBILITY_CONTROL_H_