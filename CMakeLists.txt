cmake_minimum_required(VERSION 3.24)
project(lio_sam_offline VERSION 0.4.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Warnings as errors with GCC and Clang; MSVC gets its own flags.
if(MSVC)
  set(LIO_SAM_WARNINGS /W3)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
  add_compile_options(/utf-8 /bigobj /permissive- /Zc:__cplusplus /EHsc)
else()
  set(LIO_SAM_WARNINGS -Wall -Wextra -Werror)
endif()

# Stops at the first read or write out of bounds, use after free or undefined behavior. CI runs the unit tests this way.
option(LIO_SAM_SANITIZE "Build with address and undefined behavior checks (GCC or Clang)" OFF)
if(LIO_SAM_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=undefined -D_GLIBCXX_ASSERTIONS)
  # Otherwise Eigen allocates in its own way here and the system libraries, built without the checks, cannot free it.
  add_compile_definitions(EIGEN_MALLOC_ALREADY_ALIGNED=1)
  add_link_options(-fsanitize=address,undefined)
  set(LIO_SAM_WARNINGS -Wall -Wextra)  # the checks mislead the compiler into warnings that are not there
endif()

find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search registration)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(GTSAM 4.2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)
find_package(PROJ REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(BZip2 REQUIRED)

# MCAP C++ library (header-only), releases/cpp/v2.2.0
include(FetchContent)
FetchContent_Declare(mcap
  URL https://github.com/foxglove/mcap/archive/9b4d3e36c7f7742541df33e0cff35c95de6af2a1.tar.gz
  URL_HASH SHA256=8143569e8a641200b8ff64a90ababbcd53cbc1e0f49d910c1aae32808847acda
  PATCH_COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/patch-mcap.cmake
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(mcap)

# laz-perf 3.4.0 (Apache 2.0), for LAZ files
FetchContent_Declare(lazperf
  URL https://github.com/hobuinc/laz-perf/archive/refs/tags/3.4.0.tar.gz
  URL_HASH SHA256=ddc1219cac345aee53a33b52dde6b28892e85708b848ab6831dc0c9aa795534d
  PATCH_COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/patch-lazperf.cmake
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(lazperf)
file(GLOB LAZPERF_SOURCES ${lazperf_SOURCE_DIR}/cpp/lazperf/*.cpp ${lazperf_SOURCE_DIR}/cpp/lazperf/detail/*.cpp)
add_library(lazperf STATIC ${LAZPERF_SOURCES})
target_include_directories(lazperf SYSTEM PUBLIC ${lazperf_SOURCE_DIR}/cpp)
# Its own checks of a file end the program; the ones that raise errors are added by the patch.
target_compile_definitions(lazperf PRIVATE NDEBUG)
if(NOT MSVC)
  target_compile_options(lazperf PRIVATE -w)
endif()
if(LIO_SAM_SANITIZE)
  target_compile_options(lazperf PRIVATE -fno-sanitize=undefined)  # its arithmetic wraps on purpose; memory is still checked
endif()

# Compile the settings of every sensor model in, as folder/file.
file(GLOB SENSOR_PRESETS CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/plugins/sensors plugins/sensors/*/*.yaml)
set(PRESETS "")
foreach(preset ${SENSOR_PRESETS})
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS plugins/sensors/${preset})
  file(READ plugins/sensors/${preset} text)
  string(REGEX MATCH "^# ([^\n]*)" _ "${text}")
  string(REPLACE ".yaml" "" name ${preset})
  string(APPEND PRESETS "      {\"${name}\", \"${CMAKE_MATCH_1}\", R\"yaml(${text})yaml\"},\n")
endforeach()
file(CONFIGURE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/sensor_presets.cpp @ONLY CONTENT [[
#include "sensors.hpp"

const std::vector<lio_sam_offline::Preset>& lio_sam_offline::sensorPresets() {
  static const std::vector<Preset> all = {
@PRESETS@  };
  return all;
}
]])

add_library(lio_sam STATIC src/adjustment.cpp src/advice.cpp src/audit.cpp src/big_stack.cpp src/config.cpp src/messages.cpp src/path_edit.cpp src/platform.cpp src/rebuild.cpp src/report.cpp src/seal.cpp
  src/bag_reader.cpp src/bag_mcap.cpp src/bag_ros1.cpp src/bag_sqlite.cpp src/bag_summary.cpp
  src/feature_extraction.cpp src/gnss.cpp src/image_projection.cpp src/imu.cpp
  src/imu_preintegration.cpp src/landmarks.cpp src/las.cpp plugins/approved-area/area.cpp plugins/edges-and-lines/edges.cpp plugins/las/las_read.cpp plugins/slam-log/slam_log.cpp plugins/error-log/error_log.cpp plugins/imu-visual/imu_solve.cpp plugins/my-sensors/my_sensors.cpp plugins/ros-topics/ros_topics.cpp plugins/color-themes/color_themes.cpp plugins/report-config/report_config.cpp plugins/gps-slam/gps_slam.cpp plugins/clean-map/clean.cpp plugins/merge/merge.cpp plugins/guide/guide.cpp src/loop_closure.cpp src/map_io.cpp src/map_optimization.cpp src/mapper.cpp src/misclosure.cpp src/mcap_impl.cpp
  plugins/georeference/coordinates.cpp plugins/georeference/georeference.cpp plugins/localize/localize.cpp plugins/localize-las/localize_las.cpp plugins/measure/measure.cpp plugins/recorder/ouster_recording.cpp plugins/shift/shift.cpp plugins/units/map_unit.cpp plugins/snap/snap.cpp plugins/snap/snap_landmark.cpp
  plugins/certifying-cloud/cloud.cpp
  plugins/certifying-map/board_report.cpp
  plugins/certifying-map/lines.cpp
  plugins/certifying-map/submittal.cpp
  plugins/certifying-map/verify.cpp
  plugins/trajectory/control_lines.cpp plugins/trajectory/point_errors.cpp plugins/trajectory/profile.cpp plugins/trajectory/track.cpp plugins/trajectory/track_check.cpp plugins/trajectory/track_file.cpp
  plugins/sensors/sensors.cpp plugins/sensors/velodyne/velodyne.cpp plugins/sensors/ouster/ouster.cpp
  plugins/sensors/livox/livox.cpp ${CMAKE_CURRENT_BINARY_DIR}/sensor_presets.cpp)
target_include_directories(lio_sam PUBLIC plugins/approved-area plugins/edges-and-lines plugins/las plugins/sensors plugins/georeference plugins/measure plugins/recorder plugins/shift plugins/snap plugins/trajectory plugins/certifying-map plugins/certifying-cloud plugins/localize plugins/localize-las plugins/clean-map plugins/merge plugins/guide plugins/units plugins/error-log plugins/imu-visual plugins/my-sensors plugins/ros-topics plugins/report-config plugins/color-themes)
target_include_directories(lio_sam PUBLIC src/include)
target_link_libraries(lio_sam PRIVATE lazperf)
target_include_directories(lio_sam SYSTEM PRIVATE ${mcap_SOURCE_DIR}/cpp/mcap/include)
target_link_libraries(lio_sam
  PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX gtsam ${PCL_LIBRARIES} ${OpenCV_LIBS}
  PRIVATE PROJ::proj yaml-cpp::yaml-cpp PkgConfig::LZ4 PkgConfig::ZSTD SQLite::SQLite3 BZip2::BZip2)
# The source revision, for the About box and the audit trail. Empty when not built from a git checkout.
set(LIO_SAM_REVISION "" CACHE STRING "Source revision, for a build from a copy of the sources; otherwise git says it")
if(NOT LIO_SAM_REVISION)
  execute_process(COMMAND git -C ${PROJECT_SOURCE_DIR} describe --always --dirty --exclude=* --abbrev=9
                  OUTPUT_VARIABLE LIO_SAM_REVISION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
foreach(file HEAD index)
  if(EXISTS ${PROJECT_SOURCE_DIR}/.git/${file})
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/.git/${file})
  endif()
endforeach()
set_source_files_properties(src/audit.cpp src/mapper.cpp PROPERTIES COMPILE_DEFINITIONS
  "LIO_SAM_VERSION=\"${PROJECT_VERSION}\";LIO_SAM_REVISION=\"${LIO_SAM_REVISION}\"")
if(GTSAM_USE_TBB)  # src/big_stack.cpp keeps GTSAM's work in one thread
  find_package(TBB CONFIG REQUIRED COMPONENTS tbb)
  target_link_libraries(lio_sam PUBLIC TBB::tbb)
endif()
target_include_directories(lio_sam SYSTEM PUBLIC ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_compile_options(lio_sam PRIVATE ${LIO_SAM_WARNINGS})
if(MSVC)
  set_source_files_properties(src/mcap_impl.cpp PROPERTIES COMPILE_OPTIONS "/w")
else()
  set_source_files_properties(src/mcap_impl.cpp PROPERTIES COMPILE_OPTIONS "-w")
  # GCC 13 wrongly reports out-of-bounds reads inside the Eigen code that PCL's registration uses.
  set_source_files_properties(src/loop_closure.cpp PROPERTIES COMPILE_OPTIONS "-Wno-array-bounds")
endif()

add_executable(lio-sam-offline apps/main.cpp)
if(WIN32)
  target_sources(lio-sam-offline PRIVATE apps/windows/lio-sam.manifest)
endif()
target_link_libraries(lio-sam-offline PRIVATE lio_sam)
target_compile_options(lio-sam-offline PRIVATE ${LIO_SAM_WARNINGS})
include(GNUInstallDirs)
install(TARGETS lio-sam-offline)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(lio_sam_tests tests/test_adjustment.cpp tests/test_audit.cpp tests/test_certifying_map.cpp tests/test_certifying_cloud.cpp tests/test_config.cpp tests/test_edges.cpp tests/test_measure.cpp tests/test_shift.cpp tests/test_snap.cpp tests/test_messages.cpp tests/test_path_edit.cpp tests/test_profile.cpp tests/test_rebuild.cpp tests/test_seal.cpp tests/test_bag_reader.cpp
    tests/test_approved_area.cpp tests/test_front_end.cpp tests/test_gnss.cpp tests/test_landmarks.cpp tests/test_localize.cpp tests/test_localize_las.cpp tests/test_las_read.cpp tests/test_loop_closure.cpp tests/test_map_io.cpp
    tests/test_map_optimization.cpp tests/test_mapper.cpp tests/test_point_errors.cpp tests/test_recorder.cpp tests/test_sensors.cpp tests/test_survey.cpp tests/test_track.cpp tests/test_track_check.cpp
    tests/test_track_file.cpp tests/test_imu_preintegration.cpp tests/test_slam_log.cpp tests/test_gps_slam.cpp tests/test_clean_map.cpp tests/test_merge.cpp tests/test_guide.cpp tests/test_units.cpp tests/test_error_log.cpp tests/test_imu_visual.cpp tests/test_my_sensors.cpp tests/test_ros_topics.cpp tests/test_report_config.cpp tests/test_color_themes.cpp)
  target_include_directories(lio_sam_tests SYSTEM PRIVATE ${mcap_SOURCE_DIR}/cpp/mcap/include)
  target_link_libraries(lio_sam_tests PRIVATE lio_sam lazperf GTest::gtest_main PkgConfig::LZ4 PkgConfig::ZSTD SQLite::SQLite3 BZip2::BZip2)
  target_compile_options(lio_sam_tests PRIVATE ${LIO_SAM_WARNINGS})
  # The tests of the command line run the program.
  add_dependencies(lio_sam_tests lio-sam-offline)
  set_source_files_properties(tests/test_localize.cpp tests/test_localize_las.cpp tests/test_units.cpp tests/test_error_log.cpp tests/test_my_sensors.cpp tests/test_ros_topics.cpp PROPERTIES COMPILE_DEFINITIONS
    "LIO_SAM_PROGRAM=\"$<TARGET_FILE:lio-sam-offline>\"")
  gtest_discover_tests(lio_sam_tests)

  # Too large for the repository, so this check only runs where the bag is available.
  set(LIO_SAM_CAMPUS_BAG "" CACHE PATH "Campus sample bag folder; adds the 'campus' regression test (about 5 minutes)")
  if(LIO_SAM_CAMPUS_BAG)
    add_test(NAME campus COMMAND ${CMAKE_SOURCE_DIR}/tests/baseline/check_campus.py ${LIO_SAM_CAMPUS_BAG}
                                 --program $<TARGET_FILE:lio-sam-offline>)
    set_tests_properties(campus PROPERTIES TIMEOUT 1800 PROCESSORS 4)
  endif()
endif()

option(LIO_SAM_BUILD_VIEWER "Build the desktop viewer if Qt 5 and VTK are available" ON)
if(LIO_SAM_BUILD_VIEWER)
  add_subdirectory(plugins/viewer)
endif()
