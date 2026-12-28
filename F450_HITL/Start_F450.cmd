@echo off
setlocal
set "F450_SIM_MODE=virtual"
set "F450_HITL_PORT="
set "F450_PID_PROFILE="
set "F450_PID_READBACK="

title ESP-FC F450 - Virtual Simulation

set "PROJECT=%~dp0"
set "WORLD=%PROJECT%worlds\F450_HITL.wbt"
set "WEBOTS_EXE="

if not exist "%WORLD%" (
    echo ERROR: F450 world file was not found.
    echo %WORLD%
    pause
    exit /b 1
)

if exist "%PROJECT%..\Webots\msys64\mingw64\bin\webots.exe" (
    set "WEBOTS_EXE=%PROJECT%..\Webots\msys64\mingw64\bin\webots.exe"
)

if not defined WEBOTS_EXE (
    if exist "%PROJECT%..\Webots\webots.exe" (
        set "WEBOTS_EXE=%PROJECT%..\Webots\webots.exe"
    )
)

if not defined WEBOTS_EXE (
    if defined WEBOTS_HOME (
        if exist "%WEBOTS_HOME%\msys64\mingw64\bin\webots.exe" (
            set "WEBOTS_EXE=%WEBOTS_HOME%\msys64\mingw64\bin\webots.exe"
        )
    )
)

if not defined WEBOTS_EXE (
    if exist "%ProgramFiles%\Webots\msys64\mingw64\bin\webots.exe" (
        set "WEBOTS_EXE=%ProgramFiles%\Webots\msys64\mingw64\bin\webots.exe"
    )
)

if not defined WEBOTS_EXE (
    echo ERROR: Webots executable was not located.
    echo Check the portable Webots directory.
    echo Alternatively open the world directly in Webots.
    pause
    exit /b 1
)

echo Starting F450 virtual simulation...
echo.
echo World: %WORLD%
echo.
echo No serial communication is enabled.
echo.

start "" "%WEBOTS_EXE%" "%WORLD%"

endlocal
