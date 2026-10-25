@echo off
setlocal
set "PY=%HT_PYTHON%"
if not defined PY if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if not defined PY if exist "%~dp0.venv-gui\Scripts\python.exe" set "PY=%~dp0.venv-gui\Scripts\python.exe"
if not defined PY set "PY=python"
"%PY%" -B "%~dp0cli.py" %*
set "RESULT=%ERRORLEVEL%"
endlocal & exit /b %RESULT%
