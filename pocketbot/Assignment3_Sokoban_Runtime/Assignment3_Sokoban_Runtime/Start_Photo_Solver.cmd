@echo off
cd /d "%~dp0"
python photo_solver.py
if errorlevel 1 pause
