@echo off
rem Start the Burin desktop app (build it first with cam\build.cmd).
set "EXE=%~dp0cam\build\Release\app\Burin.exe"
if not exist "%EXE%" (
  echo Burin.exe not found. Build it first: cam\build.cmd
  pause
  exit /b 1
)
start "" "%EXE%"
