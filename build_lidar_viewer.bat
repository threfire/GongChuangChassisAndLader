@echo off
setlocal

set "ROOT_DIR=%~dp0"
set "PYTHON_CMD=python"
where python >nul 2>nul
if errorlevel 1 (
    where py >nul 2>nul
    if errorlevel 1 exit /b 1
    set "PYTHON_CMD=py -3"
)

set "VENV_DIR=%ROOT_DIR%host\.venv"
if not exist "%VENV_DIR%\Scripts\python.exe" (
    echo Creating isolated build environment...
    %PYTHON_CMD% -m venv "%VENV_DIR%"
    if errorlevel 1 exit /b 1
)
set "VENV_PYTHON=%VENV_DIR%\Scripts\python.exe"

echo Installing required Python packages...
"%VENV_PYTHON%" -m pip install -r "%ROOT_DIR%host\requirements.txt"
if errorlevel 1 exit /b 1

echo Installing PyInstaller...
"%VENV_PYTHON%" -m pip install "pyinstaller>=6.0"
if errorlevel 1 exit /b 1

echo Building host\lidar_pointcloud_viewer.exe...
"%VENV_PYTHON%" -m PyInstaller --noconfirm --clean --onefile --windowed --name lidar_pointcloud_viewer --distpath "%ROOT_DIR%host" --workpath "%ROOT_DIR%host\build" --specpath "%ROOT_DIR%host\build" "%ROOT_DIR%host\lidar_pointcloud_viewer.py"
if errorlevel 1 exit /b 1

echo Build complete: %ROOT_DIR%host\lidar_pointcloud_viewer.exe
endlocal
