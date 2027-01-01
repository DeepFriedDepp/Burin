@echo off
rem Build Burin with Visual Studio 2022 (any edition, Build Tools included). Usage: cam\build.cmd [Release|Debug]
setlocal
set "CFG=%~1"
if "%CFG%"=="" set "CFG=Release"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" goto :novs
set "VS="
for /f "usebackq delims=" %%i in (`call "%VSWHERE%" -latest -products * -version "[17.0,18.0)" -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
if not defined VS goto :novs

rem vcvars64 points VCPKG_ROOT at the copy inside Visual Studio; your own VCPKG_ROOT wins
set "OWN_VCPKG=%VCPKG_ROOT%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "VCPKG=%VS%\VC\vcpkg"
if defined OWN_VCPKG set "VCPKG=%OWN_VCPKG%"
if not exist "%VCPKG%\scripts\buildsystems\vcpkg.cmake" goto :novcpkg
set "VCPKG_ROOT=%VCPKG%"
set "PATH=%VS%\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin;%VS%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja;%PATH%"

cd /d "%~dp0"
cmake -S . -B "build\%CFG%" -G Ninja -DCMAKE_BUILD_TYPE=%CFG% "-DCMAKE_TOOLCHAIN_FILE=%VCPKG%\scripts\buildsystems\vcpkg.cmake" -DVCPKG_TARGET_TRIPLET=x64-windows-static-md || exit /b 1
cmake --build "build\%CFG%" || exit /b 1
ctest --test-dir "build\%CFG%" --output-on-failure -j 6 || exit /b 1
echo.
echo Built. Start the app with Burin.cmd in the folder above.
exit /b 0

:novs
echo Visual Studio 2022 with the C++ tools was not found. See README.md, "Install".
exit /b 1

:novcpkg
echo vcpkg was not found. In the Visual Studio Installer add "vcpkg package manager", or set VCPKG_ROOT to your own copy.
exit /b 1
