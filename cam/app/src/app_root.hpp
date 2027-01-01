// The folder that holds data/ and assets/: the first one at or above the program's own folder. So it works both in the
// source tree (cam/build/<config>/app/Burin.exe) and in a folder the program was copied to with data/ and assets/.
#pragma once
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <filesystem>
#include <string>

namespace z1app {

inline const std::string& app_root() {
    static const std::string root = [] {
        namespace fs = std::filesystem;
        wchar_t exe[MAX_PATH] = {0};
        GetModuleFileNameW(nullptr, exe, MAX_PATH);
        const fs::path start = fs::path(exe).parent_path();
        std::error_code ec;
        for (fs::path d = start; !d.empty(); d = d.parent_path()) {
            if (fs::exists(d / "data" / "machine_z1.json", ec)) return d.string();
            if (d == d.root_path()) break;
        }
        return start.string();  // nothing found: the loader's error names the file it missed
    }();
    return root;
}

}  // namespace z1app
