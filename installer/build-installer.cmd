@echo off
rem Build Burin and pack it into dist\BurinSetup-<version>.exe. Needs Visual Studio 2022 and Inno Setup 6.
setlocal
cd /d "%~dp0.."

set "ISCC=%ProgramFiles(x86)%\Inno Setup 6\ISCC.exe"
if not exist "%ISCC%" set "ISCC=%LOCALAPPDATA%\Programs\Inno Setup 6\ISCC.exe"
if not exist "%ISCC%" goto :noiscc

call cam\build.cmd || exit /b 1

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "VS="
for /f "usebackq delims=" %%i in (`call "%VSWHERE%" -latest -products * -version "[17.0,18.0)" -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "RT="
for /d %%v in ("%VS%\VC\Redist\MSVC\14.*") do for /d %%c in ("%%v\x64\Microsoft.VC*.CRT") do set "RT=%%c"
if not defined RT goto :nort

rem a released program must not carry this PC's user folder in it
for %%f in (app\Burin.exe burin-cli.exe burin-guard.exe) do findstr /i /m /l /c:"%USERPROFILE%" "cam\build\Release\%%f" >nul && goto :leak

"%ISCC%" /Qp "/DRuntimeDir=%RT%" installer\burin.iss || exit /b 1
echo.
echo The installer is in the dist folder.
exit /b 0

:noiscc
echo Inno Setup 6 was not found. Install it from https://jrsoftware.org/isinfo.php
exit /b 1

:nort
echo The Visual C++ redistributable files were not found in Visual Studio.
exit /b 1

:leak
echo A built program contains your user folder path. Not packing it.
exit /b 1
