find_package(Qt5 QUIET COMPONENTS Widgets Concurrent Test)
find_package(VTK QUIET COMPONENTS CommonCore CommonDataModel GUISupportQt InteractionStyle InteractionWidgets
                                  RenderingAnnotation RenderingFreeType RenderingOpenGL2)
if(NOT Qt5_FOUND OR NOT VTK_FOUND)
  message(STATUS "Viewer: skipped (needs qtbase5-dev and libvtk9-qt-dev)")
  return()
endif()

set(CMAKE_AUTOMOC ON)
add_library(lio_sam_viewer_ui STATIC main_window.cpp main_window.hpp landmark_panel.cpp landmark_panel.hpp
            path_panel.cpp path_panel.hpp export_dialog.cpp export_dialog.hpp
            ../imu-vision/imu_view.cpp ../imu-vision/imu_view.hpp ../imu-vision/mounting.cpp ../imu-vision/mounting.hpp
            ../georeference/georeference_dialog.cpp ../georeference/georeference_dialog.hpp
            ../georeference/system_picker.cpp ../georeference/system_picker.hpp scene.cpp scene.hpp settings_dialog.cpp settings_dialog.hpp)
target_include_directories(lio_sam_viewer_ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ../imu-vision)
target_link_libraries(lio_sam_viewer_ui PUBLIC lio_sam Qt5::Widgets Qt5::Concurrent ${VTK_LIBRARIES})
target_compile_options(lio_sam_viewer_ui PRIVATE -Wall -Wextra -Werror)

add_executable(lio-sam-viewer main.cpp)
target_link_libraries(lio-sam-viewer PRIVATE lio_sam_viewer_ui)
vtk_module_autoinit(TARGETS lio_sam_viewer_ui lio-sam-viewer MODULES ${VTK_LIBRARIES})
install(TARGETS lio-sam-viewer)
configure_file(desktop/lio-sam-viewer.desktop.in lio-sam-viewer.desktop @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/lio-sam-viewer.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
install(FILES desktop/lio-sam-viewer.svg DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps)

if(BUILD_TESTING)
  add_executable(lio_sam_viewer_tests test_viewer.cpp)
  target_include_directories(lio_sam_viewer_tests SYSTEM PRIVATE ${mcap_SOURCE_DIR}/cpp/mcap/include)
  target_link_libraries(lio_sam_viewer_tests PRIVATE lio_sam_viewer_ui Qt5::Test PkgConfig::LZ4 PkgConfig::ZSTD)
  vtk_module_autoinit(TARGETS lio_sam_viewer_tests MODULES ${VTK_LIBRARIES})
  add_test(NAME viewer COMMAND lio_sam_viewer_tests)
  set_tests_properties(viewer PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 60)
endif()
