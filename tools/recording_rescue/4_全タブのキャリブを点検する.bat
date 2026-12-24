@echo off
chcp 65001 >nul
set "RESCUE_TOOL=check_recordings.py"
call "%~dp0_run.bat" --all --calib-only %*
