# Build only upstream Python bindings against the existing D1 camera library.
# No librealsense driver/backend build, installation, or robot control.
cmake_minimum_required(VERSION 3.16)
project(D1CameraPythonBinding LANGUAGES CXX)
find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter Development.Module)
if(NOT EXISTS "${LIBREALSENSE_SOURCE}/wrappers/python/python.cpp" OR NOT EXISTS "${NATIVE_LIBRARY}" OR NOT EXISTS "${PYBIND_INCLUDE}/pybind11/pybind11.h")
  message(FATAL_ERROR "Explicit upstream2.50 source, original native library and pybind headers required")
endif()
set(PYRS_FILES python.cpp c_files.cpp pyrs_advanced_mode.cpp pyrs_context.cpp
  pyrs_device.cpp pyrs_export.cpp pyrs_frame.cpp pyrs_internal.cpp pyrs_options.cpp
  pyrs_pipeline.cpp pyrs_processing.cpp pyrs_record_playback.cpp pyrs_sensor.cpp
  pyrs_types.cpp pyrsutil.cpp)
list(TRANSFORM PYRS_FILES PREPEND "${LIBREALSENSE_SOURCE}/wrappers/python/")
add_library(pyrealsense2 MODULE ${PYRS_FILES} "${LIBREALSENSE_SOURCE}/common/metadata-helper.cpp")
target_compile_features(pyrealsense2 PRIVATE cxx_std_11)
target_compile_options(pyrealsense2 PRIVATE -O1 -g0)
# The old wrapper relied on a transitive iostream include from old pybind.
# Supply that standard header for this unit without editing upstream code.
set_source_files_properties("${LIBREALSENSE_SOURCE}/wrappers/python/pyrs_device.cpp"
  PROPERTIES COMPILE_OPTIONS "-include;iostream")
target_compile_definitions(pyrealsense2 PRIVATE PYBIND11_COMPILER_TYPE="_librs_abi")
target_include_directories(pyrealsense2 PRIVATE "${LIBREALSENSE_SOURCE}/src" "${LIBREALSENSE_SOURCE}/include" "${PYBIND_INCLUDE}")
target_link_libraries(pyrealsense2 PRIVATE Python3::Module "${NATIVE_LIBRARY}")
set_target_properties(pyrealsense2 PROPERTIES PREFIX "" SUFFIX ".${Python3_SOABI}.so")
