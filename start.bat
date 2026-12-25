@echo off
rem Starts the app, which opens itself in the browser. Close this window to stop the app.
title MotoLab
cd /d "%~dp0"
set URL=http://127.0.0.1:8000

rem Already running: only open it.
curl -s %URL% | findstr /c:"MotoLab" >nul && (start "" %URL% & exit /b)

rem Installs the frontend packages the first time, and again only after they change.
fc /b package-lock.json node_modules\.installed >nul 2>&1 && goto run
call npm ci --no-audit --no-fund || goto end
copy /y package-lock.json node_modules\.installed >nul

:run
uv run --locked python -m motolab

:end
pause
