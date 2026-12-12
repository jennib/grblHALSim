@echo off
setlocal

set "simulator_app=%~dp0app.py"
if not exist "%simulator_app%" (
    echo Cannot find app.py. Keep this launcher in the grblHAL-sim-gui folder.
    pause
    exit /b 1
)

where /q py.exe
if not errorlevel 1 (
    py.exe -3 "%simulator_app%"
    goto finished
)

where /q python.exe
if errorlevel 1 (
    echo Python 3 was not found. Install Python for Windows with Tcl/Tk support.
    pause
    exit /b 1
)
python.exe "%simulator_app%"

:finished
if not errorlevel 1 exit /b 0
echo.
echo The grblHAL Simulator exited with an error. See the message above.
pause
exit /b 1
