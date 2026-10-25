@echo off
REM tools\make_bin.cmd -- generate a raw .bin from a Keil .axf, for serial OTA.
REM
REM usage:  make_bin.cmd <path-to.axf> [path-to.bin]
REM         .bin defaults to the sibling of the .axf with the same basename.
REM
REM Called from the Keil "After Build" user command, where the working directory
REM is the project's MDK-ARM folder.  ASCII only: cmd.exe parses .cmd byte-wise.
setlocal

if "%~1"=="" (
  echo [make_bin] ERROR: missing .axf argument
  exit /b 1
)
set "AXF=%~f1"
if not exist "%AXF%" (
  echo [make_bin] ERROR: .axf not found: %AXF%
  exit /b 1
)
if "%~2"=="" ( set "BIN=%~dpn1.bin" ) else ( set "BIN=%~f2" )
set "PARTS=%BIN%.parts"

REM Use a local environment setting or PATH; do not store a workstation path here.
set "FROMELF=%FROMELF_EXE%"
if defined FROMELF if not exist "%FROMELF%" (
  echo [make_bin] ERROR: FROMELF_EXE does not name an existing file.
  exit /b 1
)
if not defined FROMELF if defined KEIL_ROOT if exist "%KEIL_ROOT%\ARM\ARMCC\bin\fromelf.exe" set "FROMELF=%KEIL_ROOT%\ARM\ARMCC\bin\fromelf.exe"
for %%F in (fromelf.exe) do if not defined FROMELF if exist "%%~$PATH:F" set "FROMELF=%%~$PATH:F"
if not defined FROMELF for %%D in (
  "%ProgramFiles%\Keil_v5\ARM\ARMCC\bin"
  "%ProgramFiles(x86)%\Keil_v5\ARM\ARMCC\bin"
) do if not defined FROMELF if exist "%%~D\fromelf.exe" set "FROMELF=%%~D\fromelf.exe"
if not defined FROMELF (
  echo [make_bin] ERROR: set FROMELF_EXE or KEIL_ROOT, or add fromelf.exe to PATH.
  exit /b 1
)

REM The scatter file has a second UNINIT load region for Boot Request.  ARMCC5
REM therefore emits a directory (one file per region) for --bin.  Only ER_IROM1
REM belongs in the OTA/SWD binary; RW_BOOTREQ is RAM state and must be excluded.
if exist "%BIN%\NUL" (
  echo [make_bin] ERROR: output path is an old directory, remove it once: %BIN%
  exit /b 1
)
if exist "%PARTS%\ER_IROM1" del /q "%PARTS%\ER_IROM1"
if exist "%PARTS%\RW_BOOTREQ" del /q "%PARTS%\RW_BOOTREQ"
if exist "%PARTS%\NUL" rmdir "%PARTS%" 2>nul
if exist "%PARTS%\NUL" (
  echo [make_bin] ERROR: stale region directory is not empty: %PARTS%
  exit /b 1
)

"%FROMELF%" --bin --output "%PARTS%" "%AXF%"
if errorlevel 1 (
  echo [make_bin] ERROR: fromelf failed
  exit /b 1
)
if not exist "%PARTS%\ER_IROM1" (
  echo [make_bin] ERROR: fromelf did not emit ER_IROM1
  exit /b 1
)
copy /b /y "%PARTS%\ER_IROM1" "%BIN%" >nul
if errorlevel 1 (
  echo [make_bin] ERROR: cannot create %BIN%
  exit /b 1
)
for %%I in ("%BIN%") do set "BIN_SIZE=%%~zI"
if %BIN_SIZE% LSS 512 (
  echo [make_bin] ERROR: output is implausibly small: %BIN_SIZE% bytes
  exit /b 1
)
del /q "%PARTS%\ER_IROM1"
if exist "%PARTS%\RW_BOOTREQ" del /q "%PARTS%\RW_BOOTREQ"
rmdir "%PARTS%" 2>nul
echo [make_bin] wrote %BIN% ^(%BIN_SIZE% bytes^)
exit /b 0
