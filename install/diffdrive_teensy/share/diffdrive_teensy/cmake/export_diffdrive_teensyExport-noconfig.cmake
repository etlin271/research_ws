#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "diffdrive_teensy::diffdrive_teensy" for configuration ""
set_property(TARGET diffdrive_teensy::diffdrive_teensy APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(diffdrive_teensy::diffdrive_teensy PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libdiffdrive_teensy.so"
  IMPORTED_SONAME_NOCONFIG "libdiffdrive_teensy.so"
  )

list(APPEND _cmake_import_check_targets diffdrive_teensy::diffdrive_teensy )
list(APPEND _cmake_import_check_files_for_diffdrive_teensy::diffdrive_teensy "${_IMPORT_PREFIX}/lib/libdiffdrive_teensy.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
