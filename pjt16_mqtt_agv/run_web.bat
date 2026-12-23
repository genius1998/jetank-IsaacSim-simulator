@echo off
REM 웹 대시보드 (http://localhost:3000)
cd /d "%~dp0web"
start "PJT16 web" node server.js --port 3000
start "" http://localhost:3000
