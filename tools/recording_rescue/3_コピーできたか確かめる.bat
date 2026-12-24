@echo off
chcp 65001 >nul
set "RESCUE_TOOL=check_copy.py"
call "%~dp0_run.bat" %*
