@echo off
title NavPilot - Dual-Dashboard Simulator & Live Ocean Routing
echo ===========================================================================
echo   NavPilot: Cargo Ship Path-Planning & Live Global Ocean Routing
echo   Launching Live AIS / Searoute / Weather Server (http://127.0.0.1:8765)...
echo ===========================================================================

cd /d "%~dp0"

powershell -NoProfile -Command "try { $r = Invoke-WebRequest -UseBasicParsing -Uri 'http://127.0.0.1:8765/api/live/status' -TimeoutSec 2; if ($r.StatusCode -eq 200) { exit 0 } else { exit 1 } } catch { exit 1 }"
if %errorlevel% equ 0 (
    echo [OK] NavPilot Live Server already running on http://127.0.0.1:8765
    start "" "http://127.0.0.1:8765/#live"
    exit
)

where python >nul 2>nul
if %errorlevel% equ 0 (
    echo [1/2] Starting NavPilot Live Server...
    start "NavPilot Live Server" /MIN python server.py
    echo [2/2] Waiting until http://127.0.0.1:8765 responds...
    powershell -NoProfile -Command "for ($i=0; $i -lt 25; $i++) { try { $r = Invoke-WebRequest -UseBasicParsing -Uri 'http://127.0.0.1:8765/api/live/status' -TimeoutSec 1; if ($r.StatusCode -eq 200) { exit 0 } } catch {}; Start-Sleep -Milliseconds 400 }; exit 1"
    if %errorlevel% equ 0 (
        start "" "http://127.0.0.1:8765/#live"
        echo [READY] NavPilot opened at http://127.0.0.1:8765/#live
    ) else (
        echo [WARN] Server slow to respond; opening http://127.0.0.1:8765 anyway...
        start "" "http://127.0.0.1:8765/#live"
    )
) else (
    echo [WARN] Python not found on PATH. Opening offline fallback via index.html...
    start "" "%~dp0index.html"
)
exit
