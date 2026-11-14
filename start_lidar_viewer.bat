@echo off
setlocal

set "SCRIPT_DIR=%~dp0host"
set "EXE_PATH=%SCRIPT_DIR%\lidar_pointcloud_viewer.exe"

if not exist "%EXE_PATH%" (
    echo lidar_pointcloud_viewer.exe not found. Building it now...
    call "%~dp0build_lidar_viewer.bat"
    if errorlevel 1 exit /b 1
)

if not exist "%EXE_PATH%" exit /b 1
"%EXE_PATH%" %*
set "EXIT_CODE=%errorlevel%"
endlocal & exit /b %EXIT_CODE%
