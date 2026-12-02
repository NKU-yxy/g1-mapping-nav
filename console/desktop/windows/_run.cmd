@echo off
setlocal
set "APP=%~dp0..\g1.py"
set "PROBE=import sys; sys.exit(sys.version_info < (3, 10))"
py -3 -c "%PROBE%" >nul 2>nul && (py -3 "%APP%" %* & goto done)
python -c "%PROBE%" >nul 2>nul && (python "%APP%" %* & goto done)
echo Python 3.10+ not found. Install it from https://www.python.org/downloads/
pause
exit /b 1
:done
if errorlevel 1 pause
