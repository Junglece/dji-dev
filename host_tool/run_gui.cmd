@echo off
setlocal
set "PY=%HT_GUI_PYTHON%"
if not defined PY if exist "%~dp0.venv-gui\Scripts\python.exe" set "PY=%~dp0.venv-gui\Scripts\python.exe"
if not defined PY set "PY=python"
"%PY%" -c "import PySide6, pyqtgraph, numpy, serial" >nul 2>&1
if errorlevel 1 (
  echo Install requirements-gui.txt or set HT_GUI_PYTHON. See README.md.
  exit /b 1
)
"%PY%" -B "%~dp0qt_gui.py" %*
set "RESULT=%ERRORLEVEL%"
endlocal & exit /b %RESULT%
