@echo off
setlocal
cd /d "%~dp0"
set "PROJECT=%~dp0.."
set "VENDOR=%PROJECT%\tools\pocket-bot-downloads-main"
set "AVR=%PROJECT%\tools\avr8-gnu-toolchain-win32_x86_64\bin"
if not exist "%VENDOR%\firmware\src\drivers\adc.c" goto missing
if not exist "%AVR%\avr-gcc.exe" goto missing
where python >nul 2>&1
if errorlevel 1 (set "PY=py -3") else (set "PY=python")
%PY% build_firmware.py "%VENDOR%" --toolchain "%AVR%" --test S --out "%~dp0TEST_STRAIGHT_STABLE.hex"
if errorlevel 1 goto failed
echo Build completed: TEST_STRAIGHT_STABLE.hex
pause
exit /b 0
:missing
echo Extract the straight_stability_test folder inside Assignment3_Sokoban_Runtime.
echo The original tools folder must be present.
:failed
echo Build failed. Do not flash any old HEX from this folder.
pause
exit /b 1
