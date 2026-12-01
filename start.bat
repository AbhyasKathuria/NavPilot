@echo off
title NavPilot - Dual-Dashboard Simulator & Live Ocean Routing
echo ===========================================================================
echo   NavPilot: Cargo Ship Path-Planning & Live Global Ocean Routing
echo   Starting local backend proxy server (http://127.0.0.1:8765)...
echo ===========================================================================

cd /d "%~dp0"

where python >nul 2>nul
if %errorlevel% equ 0 (
    echo [1/2] Launching NavPilot Live API & Simulation Server...
    start "NavPilot Live Server" /MIN python server.py
    echo [2/2] Waiting for server startup...
    timeout /t 2 /nobreak >nul
    start "" "http://127.0.0.1:8765"
    echo NavPilot opened at http://127.0.0.1:8765 (close the minimized server window to stop).
) else (
    echo [WARN] Python not found on PATH. Opening Dashboard 1 offline via index.html...
    start "" "%~dp0index.html"
)
exit
