@echo off
REM Usage: run_gui_pc.bat [broker IP]   (default: Raspberry Pi on the hotspot)
cd /d "%~dp0gui"
set BROKER=%~1
if "%BROKER%"=="" set BROKER=172.20.10.7
start "" ..\venv\Scripts\pythonw.exe remote_gui.py --broker %BROKER% --no-db
