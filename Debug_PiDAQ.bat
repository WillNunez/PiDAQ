@echo off
setlocal enabledelayedexpansion
title PiDAQ Live Debug Terminal
color 0a

echo ======================================================================
echo    WILL NUNEZ RACING // PiDAQ LIVE DEBUG TERMINAL
echo ======================================================================
echo.

set "PI_USER=will_nunez"
set "TARGET=%~1"

if not "%TARGET%"=="" (
    echo [*] Connecting to specified host: %PI_USER%@%TARGET%
    goto :connect
)

echo [*] Searching for Raspberry Pi (Ethernet / mDNS / Wi-Fi)...
for %%H in (printrpi.local 169.254.142.134 192.168.4.43) do (
    echo     Testing %%H ...
    ssh -o BatchMode=yes -o ConnectTimeout=2 -o StrictHostKeyChecking=accept-new %PI_USER%@%%H "exit 0" >nul 2>&1
    if !errorlevel! EQU 0 (
        set "TARGET=%%H"
        goto :connect
    )
)

echo.
echo [-] Could not auto-detect the Pi at printrpi.local, 169.254.142.134, or 192.168.4.43.
set /p TARGET="Enter Pi IP address (or press Enter to exit): "
if "%TARGET%"=="" exit /b 1

:connect
echo.
echo [+] Connected! Opening live telemetry debugger on %TARGET% ...
echo     (Web Dashboard also available at http://%TARGET%:8080/channels)
echo.
ssh -t -o StrictHostKeyChecking=accept-new %PI_USER%@%TARGET% "python3 /home/will_nunez/Data_logger/monitor_live.py"
echo.
pause
