# Burin desktop app: Dear ImGui + GLFW + OpenGL 3.3 on top of the z1cam library.
find_package(OpenGL REQUIRED)
find_package(glfw3 CONFIG REQUIRED)
find_package(GLEW CONFIG REQUIRED)

set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/imgui)
add_library(z1_imgui STATIC
  ${IMGUI_DIR}/imgui.cpp
  ${IMGUI_DIR}/imgui_draw.cpp
  ${IMGUI_DIR}/imgui_tables.cpp
  ${IMGUI_DIR}/imgui_widgets.cpp
  ${IMGUI_DIR}/imgui_stdlib.cpp
  ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
  ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(z1_imgui PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
target_link_libraries(z1_imgui PUBLIC glfw OpenGL::GL)
if(MSVC)
  target_compile_options(z1_imgui PRIVATE /W0)
endif()

add_executable(z1cam_app WIN32
  src/main.cpp
  src/gfx.cpp
  src/viewer.cpp
  src/app_state.cpp
  src/phone_send.cpp
  src/ui_common.cpp
  src/history.cpp
  src/notify.cpp
  src/toollib_ui.cpp
  src/app_icon.cpp
  src/look.cpp
  src/kerf_gl.cpp
)
target_link_libraries(z1cam_app PRIVATE z1cam z1_imgui GLEW::GLEW glfw OpenGL::GL comdlg32 ws2_32 iphlpapi advapi32)
set_target_properties(z1cam_app PROPERTIES OUTPUT_NAME "Burin")
# the icon (assets/icon/windows/app_icon.ico) in the .exe as "GLFW_ICON" (Explorer, shortcuts, and the
# window class icon GLFW takes); built without it when the file is not there
if(WIN32 AND EXISTS "${BURIN_ICON}")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/z1cam_app_icon.rc" "GLFW_ICON ICON \"${BURIN_ICON}\"\n")
  set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/z1cam_app_icon.rc" PROPERTIES OBJECT_DEPENDS "${BURIN_ICON}")
  target_sources(z1cam_app PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/z1cam_app_icon.rc")
  target_compile_definitions(z1cam_app PRIVATE BURIN_HAVE_ICON=1)
  message(STATUS "Burin: app icon ${BURIN_ICON}")
else()
  message(STATUS "Burin: no app icon (${BURIN_ICON} not found): built without one")
endif()
if(MSVC)
  # keep a normal main() with the WIN32 (no console) subsystem
  target_link_options(z1cam_app PRIVATE /ENTRY:mainCRTStartup)
endif()
