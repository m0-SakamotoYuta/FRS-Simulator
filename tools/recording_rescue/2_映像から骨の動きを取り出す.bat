@echo off
chcp 65001 >nul
set "RESCUE_TOOL=mp4_to_pose.py"
call "%~dp0_run.bat" %*
