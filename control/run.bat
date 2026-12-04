@echo off
rem Run a Talos control script with the sim's Python environment, from anywhere:
rem
rem   control\run.bat scan.py
rem   control\run.bat set_ids.py
rem   control\run.bat calibrate.py
rem   control\run.bat watch.py --twin
rem   control\run.bat first_move.py
rem
rem It uses the same environment as sim\run.bat (%USERPROFILE%\.venvs\talos-sim, or
rem TALOS_SIM_VENV), so run sim\run.bat once first to create it. The servo packages
rem (control\requirements.txt) are added the first time. Like sim\run.bat, it runs the
rem base Python with the environment's packages, because Smart App Control can block
rem the environment's own python.exe.
setlocal

set "REPO=%~dp0.."
if "%TALOS_SIM_VENV%"=="" set "TALOS_SIM_VENV=%USERPROFILE%\.venvs\talos-sim"
set "VENV=%TALOS_SIM_VENV%"

if not exist "%VENV%\pyvenv.cfg" (
    echo No Python environment at %VENV% yet. Run sim\run.bat once to create it, then this again.
    goto fail
)
if not exist "%VENV%\Lib\site-packages\scservo_sdk" (
    echo First run: adding the servo packages to %VENV% ...
    uv pip install --python "%VENV%" -r "%REPO%\control\requirements.txt" || goto fail
)

for /f "tokens=1,* delims==" %%A in ('findstr /b /c:"home" "%VENV%\pyvenv.cfg"') do set "BASE=%%B"
for /f "tokens=*" %%A in ("%BASE%") do set "BASE=%%A"
if not exist "%BASE%\python.exe" (
    echo Can't find the Python that %VENV% was made from:
    echo   %BASE%
    goto fail
)
set "PYTHONPATH=%VENV%\Lib\site-packages"

cd /d "%REPO%"
if "%~1"=="" (
    "%BASE%\python.exe" control\scan.py
) else (
    "%BASE%\python.exe" control\%*
)
if errorlevel 1 goto fail
exit /b 0

:fail
echo.
pause
exit /b 1
