find_package(VTK QUIET COMPONENTS CommonCore CommonDataModel GUISupportQt InteractionStyle InteractionWidgets
                                  RenderingAnnotation RenderingFreeType RenderingOpenGL2)
# The Qt that VTK was built with: 5 on Ubuntu 24.04, 6 from conda-forge (Windows).
set(Qt_FOUND FALSE)
if(VTK_FOUND)
  if(NOT VTK_QT_VERSION)
    set(VTK_QT_VERSION 5)
  endif()
  find_package(Qt${VTK_QT_VERSION} QUIET COMPONENTS Widgets Concurrent Network Test)
  set(Qt_FOUND ${Qt${VTK_QT_VERSION}_FOUND})
endif()
if(NOT Qt_FOUND OR NOT VTK_FOUND)
  message(STATUS "Viewer: skipped (needs Qt 5.15 or 6 and VTK with Qt support: qtbase5-dev and libvtk9-qt-dev on Ubuntu)")
  return()
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
add_library(lio_sam_viewer_ui STATIC main_window.cpp main_window.hpp main_menu.cpp trajectory_editor.cpp node_panel.cpp node_panel.hpp
            help_window.cpp help_window.hpp guide.qrc scroll_panel.hpp landmark_panel.cpp landmark_panel.hpp
            path_panel.cpp path_panel.hpp export_dialog.cpp export_dialog.hpp
            ../audit/audit_window.cpp ../audit/audit_window.hpp ../audit/seal_dialog.cpp ../audit/seal_dialog.hpp
            ../rebuild/rebuild_dialog.cpp ../rebuild/rebuild_dialog.hpp
            ../imu-vision/imu_view.cpp ../imu-vision/imu_view.hpp ../imu-vision/mounting.cpp ../imu-vision/mounting.hpp
            ../measure/measure_overlay.cpp ../measure/measure_overlay.hpp ../measure/measure_panel.cpp ../measure/measure_panel.hpp
            ../certifying-map/certifying_window.cpp ../las/las_window.cpp ../localize/localize_window.cpp
            ../localize-las/localize_las_window.cpp ../localize-las/localize_las_dialog.cpp ../localize-las/localize_las_dialog.hpp
            ../approved-area/area_tool.cpp ../approved-area/area_tool.hpp ../approved-area/area_window.cpp
            ../measure/measure_window.cpp ../edges-and-lines/edges_window.cpp ../slam-log/slam_log_window.cpp ../error-log/error_log_window.cpp ../error-log/logs_tab.cpp ../ros-topics/topics_tab.cpp ../report-config/config_tab.cpp ../imu-visual/imu_visual_dialog.cpp ../imu-visual/imu_visual_dialog.hpp ../imu-angles/angles.cpp ../imu-angles/angles.hpp ../imu-angles/angles_window.cpp ../imu-angles/angles_window.hpp ../guide/guide_window.cpp ../clean-map/clean_window.cpp ../snap/snap_marker.cpp ../snap/snap_marker.hpp ../snap/snap_window.cpp
            ../shift/shift_overlay.cpp ../shift/shift_overlay.hpp ../shift/shift_panel.cpp ../shift/shift_panel.hpp ../shift/shift_window.cpp
            ../recorder/ouster_sensor.cpp ../recorder/ouster_sensor.hpp ../recorder/record_dialog.cpp ../recorder/record_dialog.hpp
            ../params/presets.cpp ../params/presets.hpp
            ../georeference/georeference_dialog.cpp ../georeference/georeference_dialog.hpp
            ../georeference/system_picker.cpp ../georeference/system_picker.hpp
            ../trajectory/track_graph.cpp ../trajectory/track_graph.hpp ../trajectory/trajectory_panel.cpp ../trajectory/trajectory_panel.hpp
            ../trajectory/trajectory_dialogs.cpp ../trajectory/trajectory_dialogs.hpp scene.cpp scene.hpp settings_dialog.cpp settings_dialog.hpp)
target_include_directories(lio_sam_viewer_ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ../imu-vision ../imu-visual ../imu-angles ../params ../rebuild ../audit)
target_link_libraries(lio_sam_viewer_ui PUBLIC lio_sam Qt::Widgets Qt::Concurrent Qt::Network ${VTK_LIBRARIES})
target_compile_definitions(lio_sam_viewer_ui PUBLIC LIO_SAM_VERSION="${PROJECT_VERSION}")
set_source_files_properties(main_menu.cpp PROPERTIES COMPILE_DEFINITIONS LIO_SAM_REVISION="${LIO_SAM_REVISION}")
target_compile_options(lio_sam_viewer_ui PRIVATE ${LIO_SAM_WARNINGS})

add_executable(lio-sam-viewer main.cpp)
if(WIN32)
  # A window, not a console program.
  set_target_properties(lio-sam-viewer PROPERTIES WIN32_EXECUTABLE ON)
  target_sources(lio-sam-viewer PRIVATE ${PROJECT_SOURCE_DIR}/apps/windows/lio-sam.manifest)
  target_link_options(lio-sam-viewer PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/ENTRY:mainCRTStartup>)
endif()
target_link_libraries(lio-sam-viewer PRIVATE lio_sam_viewer_ui)
vtk_module_autoinit(TARGETS lio_sam_viewer_ui lio-sam-viewer MODULES ${VTK_LIBRARIES})
install(TARGETS lio-sam-viewer)
if(UNIX AND NOT APPLE)
  configure_file(desktop/lio-sam-viewer.desktop.in lio-sam-viewer.desktop @ONLY)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/lio-sam-viewer.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
  install(FILES desktop/lio-sam-viewer.svg DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps)
endif()

if(BUILD_TESTING)
  add_executable(lio_sam_viewer_tests test_viewer.cpp)
  target_include_directories(lio_sam_viewer_tests SYSTEM PRIVATE ${mcap_SOURCE_DIR}/cpp/mcap/include)
  target_include_directories(lio_sam_viewer_tests PRIVATE ${PROJECT_SOURCE_DIR}/tests)
  target_link_libraries(lio_sam_viewer_tests PRIVATE lio_sam_viewer_ui Qt::Test PkgConfig::LZ4 PkgConfig::ZSTD)
  vtk_module_autoinit(TARGETS lio_sam_viewer_tests MODULES ${VTK_LIBRARIES})
  add_test(NAME viewer COMMAND lio_sam_viewer_tests)
  set(environment "QT_QPA_PLATFORM=offscreen")
  if(WIN32)  # without a screen, Qt finds no fonts there and draws every letter as a wide box
    file(TO_CMAKE_PATH "$ENV{SystemRoot}/Fonts" fonts)
    list(APPEND environment "QT_QPA_FONTDIR=${fonts}")
  endif()
  set_tests_properties(viewer PROPERTIES ENVIRONMENT "${environment}" TIMEOUT 300)
endif()
