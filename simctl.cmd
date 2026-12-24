@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "python=%~dp0.runtime\python\python.exe"
if not exist "%python%" set "python=%~dp0.venv\Scripts\python.exe"
if not exist "%python%" set "python=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if defined SIMCTL_PYTHON set "python=%SIMCTL_PYTHON%"
if exist "%python%" goto launch
where.exe py.exe >nul 2>&1
if errorlevel 1 goto missing
py.exe -3 -I -B -X utf8 "%~dp0simctl.py" %*
exit /b %errorlevel%
:launch
"%python%" -I -B -X utf8 "%~dp0simctl.py" %*
exit /b %errorlevel%
:missing
echo Python 3.11+ required. Set SIMCTL_PYTHON to python.exe or see README.md. 1>&2
exit /b 2
