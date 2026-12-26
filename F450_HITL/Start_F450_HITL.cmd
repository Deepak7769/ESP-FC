@echo off
setlocal

title ESP-FC F450 - HITL Simulation

set "PROJECT=%~dp0"
set "WORLD=%PROJECT%worlds\F450_HITL.wbt"
set "WEBOTS_EXE="
set "F450_SIM_MODE="
set "F450_HITL_PORT="

if not exist "%WORLD%" (
    echo ERROR: F450 world was not found.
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
    echo ERROR: Webots executable was not found.
    pause
    exit /b 1
)

echo.
echo ESP-FC F450 simulation
echo.
echo 1. Virtual demonstration
echo 2. Firmware communication monitor
echo 3. Firmware-controlled virtual aircraft
echo.

choice /C 123 /N /M "Select mode [1-3]: "

if errorlevel 3 goto hitl
if errorlevel 2 goto monitor
if errorlevel 1 goto virtual

exit /b 1

:virtual
set "F450_SIM_MODE=virtual"
goto launch

:monitor
set "F450_SIM_MODE=monitor"
goto select_port

:hitl
set "F450_SIM_MODE=hitl"
goto select_port

:select_port

echo.
echo Use only a dedicated simulation board.
echo Physical ESCs and motors must be disconnected.
echo.

set /p "F450_HITL_PORT=Enter the intended COM port: "

powershell.exe -NoProfile -NonInteractive -Command "if ($env:F450_HITL_PORT -notmatch '^COM[1-9][0-9]*$') { exit 1 }"

if errorlevel 1 (
    echo ERROR: Invalid COM port.
    pause
    exit /b 1
)

:launch

echo.
echo Starting F450 simulation...
echo Mode: %F450_SIM_MODE%
echo.

start "" "%WEBOTS_EXE%" "%WORLD%"

endlocal
