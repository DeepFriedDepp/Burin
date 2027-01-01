#include "app_icon.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <map>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

bool app_icon_rgba(int size, std::vector<unsigned char>& rgba) {
#if defined(_WIN32) && defined(BURIN_HAVE_ICON)
    HICON h = (HICON)LoadImageW(GetModuleHandleW(nullptr), L"GLFW_ICON", IMAGE_ICON, size, size, 0);
    if (!h) return false;
    ICONINFO ii{};
    bool ok = false;
    if (GetIconInfo(h, &ii)) {
        HDC dc = GetDC(nullptr);
        BITMAPINFO bi{};
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = size;
        bi.bmiHeader.biHeight = -size;  // top row first
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 32;
        bi.bmiHeader.biCompression = BI_RGB;
        std::vector<unsigned char> bgra((size_t)size * size * 4), mask((size_t)size * size * 4);
        if (ii.hbmColor && GetDIBits(dc, ii.hbmColor, 0, size, bgra.data(), &bi, DIB_RGB_COLORS) == size) {
            bool any_alpha = false;
            for (size_t i = 3; i < bgra.size(); i += 4) any_alpha |= bgra[i] != 0;
            // an icon without an alpha channel: the AND mask says what is transparent
            const bool have_mask = !any_alpha && ii.hbmMask && GetDIBits(dc, ii.hbmMask, 0, size, mask.data(), &bi, DIB_RGB_COLORS) == size;
            rgba.resize(bgra.size());
            for (size_t i = 0; i < bgra.size(); i += 4) {
                rgba[i] = bgra[i + 2];
                rgba[i + 1] = bgra[i + 1];
                rgba[i + 2] = bgra[i];
                rgba[i + 3] = any_alpha ? bgra[i + 3] : (have_mask && mask[i] ? 0 : 255);
            }
            ok = true;
        }
        ReleaseDC(nullptr, dc);
        if (ii.hbmColor) DeleteObject(ii.hbmColor);
        if (ii.hbmMask) DeleteObject(ii.hbmMask);
    }
    DestroyIcon(h);
    return ok;
#else
    (void)size;
    (void)rgba;
    return false;
#endif
}

bool app_icon_apply(GLFWwindow* w) {
    std::vector<unsigned char> px[3];
    GLFWimage img[3];
    const int sizes[3] = {16, 32, 48};
    int n = 0;
    for (int k = 0; k < 3; ++k)
        if (app_icon_rgba(sizes[k], px[k])) img[n++] = {sizes[k], sizes[k], px[k].data()};
    if (!n) return false;
    glfwSetWindowIcon(w, n, img);
    return true;
}

unsigned int app_icon_texture(int size) {
    static std::map<int, unsigned int> made;
    auto it = made.find(size);
    if (it != made.end()) return it->second;
    std::vector<unsigned char> px;
    unsigned int tex = 0;
    if (app_icon_rgba(size, px)) {
        GLuint t = 0;
        glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, size, size, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glBindTexture(GL_TEXTURE_2D, 0);
        tex = t;
    }
    made[size] = tex;
    return tex;
}
