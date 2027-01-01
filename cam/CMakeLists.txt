cmake_minimum_required(VERSION 3.20)
project(z1cam CXX)
# the app icon (assets/icon/); Windows resources need the RC compiler
if(WIN32)
  enable_language(RC)
endif()
get_filename_component(BURIN_ICON_DEFAULT "${CMAKE_CURRENT_SOURCE_DIR}/../assets/icon/windows/app_icon.ico" ABSOLUTE)
set(BURIN_ICON "${BURIN_ICON_DEFAULT}" CACHE FILEPATH "Windows icon (.ico) for Burin.exe and burin-cli.exe")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_options(/W4 /permissive- /utf-8 /fp:precise /EHsc)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
  # keep this PC's folder names (the user name among them) out of the programs: __FILE__ would carry them
  file(TO_NATIVE_PATH "${CMAKE_BINARY_DIR}/" BURIN_TRIM_BUILD)
  file(TO_NATIVE_PATH "${CMAKE_SOURCE_DIR}/" BURIN_TRIM_SOURCE)
  add_compile_options("/d1trimfile:${BURIN_TRIM_BUILD}" "/d1trimfile:${BURIN_TRIM_SOURCE}")
else()
  add_compile_options(-Wall -Wextra -O2)
endif()

# Boost.Geometry (header-only), for 2D offsets. GLFW, GLEW and Boost come from vcpkg (vcpkg.json).
find_package(Boost CONFIG REQUIRED)

add_library(z1cam STATIC
  src/z1cam/json.cpp
  src/z1cam/stl.cpp
  src/z1cam/gcode.cpp
  src/z1cam/tool.cpp
  src/z1cam/mesh_index.cpp
  src/z1cam/stocksim.cpp
  src/z1cam/lint.cpp
  src/z1cam/guard.cpp
  src/z1cam/machine.cpp
  src/z1cam/scene.cpp
  src/z1cam/hull.cpp
  src/z1cam/job.cpp
  src/z1cam/toolpath.cpp
  src/z1cam/post.cpp
  src/z1cam/pipeline.cpp
  src/z1cam/geom2d.cpp
  src/z1cam/design.cpp
  src/z1cam/dxf.cpp
  src/z1cam/toolpath2d.cpp
  src/z1cam/stockplayer.cpp
  src/z1cam/qr.cpp
  src/z1cam/origin.cpp
  src/z1cam/reach.cpp
  src/z1cam/rescue.cpp
  src/z1cam/routines.cpp
  src/z1cam/recommend.cpp
  src/z1cam/speed.cpp
  src/z1cam/measure.cpp
  src/z1cam/export.cpp
  src/z1cam/ridge.cpp
  src/z1cam/numtext.cpp
  src/z1cam/mark.cpp
  src/z1cam/sheet_html.cpp
  src/z1cam/cutout.cpp
  src/z1cam/rotary.cpp
  src/z1cam/thread.cpp
  src/z1cam/twosided.cpp
)
target_include_directories(z1cam PUBLIC src)
target_include_directories(z1cam PRIVATE third_party)
target_link_libraries(z1cam PUBLIC Boost::headers)
target_compile_definitions(z1cam PUBLIC BOOST_ALL_NO_LIB)
if(MSVC)
  target_compile_options(z1cam PUBLIC /bigobj)
endif()
find_package(Threads REQUIRED)
target_link_libraries(z1cam PUBLIC Threads::Threads)

add_executable(z1guard apps/z1guard.cpp)
target_link_libraries(z1guard PRIVATE z1cam)
set_target_properties(z1guard PROPERTIES OUTPUT_NAME burin-guard)

add_executable(z1cam_cli apps/z1cam_cli.cpp)
target_link_libraries(z1cam_cli PRIVATE z1cam)
set_target_properties(z1cam_cli PROPERTIES OUTPUT_NAME burin-cli)
# the app icon in burin-cli.exe too (Explorer), when the icon file exists
if(WIN32 AND EXISTS "${BURIN_ICON}")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/z1cam_cli_icon.rc" "1 ICON \"${BURIN_ICON}\"\n")
  set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/z1cam_cli_icon.rc" PROPERTIES OBJECT_DEPENDS "${BURIN_ICON}")
  target_sources(z1cam_cli PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/z1cam_cli_icon.rc")
endif()

enable_testing()
add_executable(z1cam_tests tests/test_main.cpp)
target_compile_definitions(z1cam_tests PRIVATE Z1_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}" Z1_TEMP_DIR="${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(z1cam_tests PRIVATE z1cam)
# the same checks in six shards, side by side (no arguments: all of them in one run)
foreach(shard 0 1 2 3 4 5)
  add_test(NAME z1cam_tests_${shard} COMMAND z1cam_tests --shard ${shard}/6)
endforeach()

option(BURIN_APP "Build the Burin desktop app" ON)
if(BURIN_APP)
  add_subdirectory(app)
endif()
