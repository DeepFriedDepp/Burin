// the app icon (assets/icon/). The build embeds assets/icon/windows/app_icon.ico as the
// resource "GLFW_ICON" (the .exe, Explorer, shortcuts; GLFW also takes it as the window class icon); at run time the window gets
// its 16 / 32 / 48 px images explicitly and the About dialog shows the 128 px one. Without the icon file the build has no icon
// resource and every function here returns false / 0.
#pragma once
#include <vector>

struct GLFWwindow;

// The icon at size x size from the exe's resources, as RGBA rows (top row first). False when the build has no icon.
bool app_icon_rgba(int size, std::vector<unsigned char>& rgba);
// Sets the window / taskbar icon (16, 32 and 48 px). False when the build has no icon.
bool app_icon_apply(GLFWwindow* w);
// An OpenGL texture of the icon at `size` px (made once, kept); 0 when the build has no icon.
unsigned int app_icon_texture(int size);
