@echo off
rem Compile-only check for the straight-line test firmware. NO upload, NO motor command.
cd /d "%~dp0"
set "PENV=%USERPROFILE%\.platformio\penv\Scripts"
set "PIO=%PENV%\pio.exe"
if not exist "%PIO%" set "PIO=pio"
echo ==== %DATE% %TIME% > build_log.txt
echo PIO=%PIO% >> build_log.txt
"%PIO%" --version >> build_log.txt 2>&1
echo ==== pio run (compile only) >> build_log.txt
"%PIO%" run -d . -e straight_test >> build_log.txt 2>&1
echo EXITCODE=%ERRORLEVEL% >> build_log.txt
"%PIO%" device list --json-output > serial_ports.json 2>&1
"%PIO%" device list > serial_ports.txt 2>&1
"%PENV%\python.exe" -c "import serial,sys;print('pyserial',serial.__version__,sys.version)" > host_python_check.txt 2>&1
dir /b "%USERPROFILE%\.platformio\packages" > pio_packages.txt 2>&1
echo DONE >> build_log.txt
