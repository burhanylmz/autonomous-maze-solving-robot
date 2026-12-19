@echo off
chcp 65001 >nul
title ASELSAN / Robotik Projesi - Otonom Labirent Cozen Robot Simulatoru
echo ===============================================================================
echo   OTONOM LABIRENT COZEN ROBOT - GOMULU C (SIL) ^& YER KONTROL ISTASYONU
echo ===============================================================================
echo.

where gcc >nul 2>nul
if %ERRORLEVEL% EQU 0 (
    echo [BILGI] GCC C Derleyicisi bulundu, firmware/robot_firmware.c derleniyor...
    gcc -shared -O2 -o firmware\robot_firmware.dll firmware\robot_firmware.c
)

echo [BILGI] Simulator ve Yer Kontrol Istasyonu baslatiliyor...
py "%~dp0simulator.py"
pause
