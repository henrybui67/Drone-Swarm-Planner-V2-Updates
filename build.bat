@echo off
setlocal

echo ============================================================
echo  Drone Swarm Simulator - Windows Build Script
echo ============================================================

:: Requires: CMake >= 3.16, Visual Studio (MSVC) or MinGW-w64
:: First run downloads SFML via git (needs internet + git in PATH)

set BUILD_DIR=build

if not exist "%BUILD_DIR%" (
    echo [1/3] Creating build directory...
    mkdir "%BUILD_DIR%"
)

echo [2/3] Configuring with CMake...
cmake -S . -B "%BUILD_DIR%" -DCMAKE_BUILD_TYPE=Release
if %ERRORLEVEL% NEq 0 (
    echo.
    echo ERROR: CMake configuration failed.
    echo Make sure CMake and a C++ compiler are installed and in PATH.
    pause
    exit /b 1
)

echo [3/3] Building...
cmake --build "%BUILD_DIR%" --config Release --parallel
if %ERRORLEVEL% NEq 0 (
    echo.
    echo ERROR: Build failed. See output above.
    pause
    exit /b 1
)

echo.
echo ============================================================
echo  Build successful!
echo  Executable: %BUILD_DIR%\Release\DroneSwarm.exe
echo              (or %BUILD_DIR%\DroneSwarm.exe for MinGW)
echo ============================================================
echo.
echo Launching...
if exist "%BUILD_DIR%\Release\DroneSwarm.exe" (
    "%BUILD_DIR%\Release\DroneSwarm.exe"
) else if exist "%BUILD_DIR%\DroneSwarm.exe" (
    "%BUILD_DIR%\DroneSwarm.exe"
) else (
    echo Could not find the executable. Check the build output.
)

pause
