@echo off
setlocal

title F450 Simulation PID Tuning

set "PROJECT=%~dp0"

if not exist "%PROJECT%pid_panel.py" (
    echo ERROR: PID tuning panel was not found.
    pause
    exit /b 1
)

if exist "%PROJECT%..\.venv\Scripts\python.exe" (
    "%PROJECT%..\.venv\Scripts\python.exe" "%PROJECT%pid_panel.py"
    goto finished
)

if exist "%PROJECT%python\python.exe" (
    "%PROJECT%python\python.exe" "%PROJECT%pid_panel.py"
    goto finished
)

python "%PROJECT%pid_panel.py"

:finished

if errorlevel 1 (
    echo.
    echo PID tuning panel exited with an error.
    echo Verify Python and Tkinter availability.
    pause
    exit /b 1
)

endlocal
