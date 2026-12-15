@echo off
cd /d "%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
    py -3 simulator.py %*
) else (
    python simulator.py %*
)
if errorlevel 1 pause
