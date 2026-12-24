@echo off
setlocal
set "PY="
for %%P in ("%~dp0..\..\.venv\Scripts\python.exe" "C:\FRS-Simulator\.venv\Scripts\python.exe" "%USERPROFILE%\Desktop\FRS-Simulator\.venv\Scripts\python.exe") do if not defined PY if exist "%%~P" set "PY=%%~P"
if defined PY goto run
echo [ERROR] .venv of FRS-Simulator was not found.
echo Expected: C:\FRS-Simulator\.venv\Scripts\python.exe
if not defined RESCUE_NOPAUSE pause
exit /b 9
:run
"%PY%" -X utf8 "%~dp0%RESCUE_TOOL%" %*
set "RC=%ERRORLEVEL%"
echo.
if not defined RESCUE_NOPAUSE pause
exit /b %RC%
