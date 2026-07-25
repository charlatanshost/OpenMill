@echo off
echo ========================================================
echo                  Starting OpenMill...
echo ========================================================
echo.
echo Building and running in release mode for best performance.
echo (This may take a moment if it's your first time compiling the release profile...)
echo.
echo Capturing the console output to openmill.log so any GPU /
echo shader error survives an unexpected exit.
echo.

REM Redirect stderr to stdout and pipe everything to a log file
REM while still showing it in the console window.
cargo run -p openmill-ui --release >openmill.log 2>&1

echo.
echo ========================================================
echo OpenMill exited with code %ERRORLEVEL%.
echo Full output is in openmill.log next to this script.
echo ========================================================
type openmill.log | findstr /R /C:"error" /C:"panic" /C:"wgpu" /C:"extract_iso_surface"
echo.
pause
