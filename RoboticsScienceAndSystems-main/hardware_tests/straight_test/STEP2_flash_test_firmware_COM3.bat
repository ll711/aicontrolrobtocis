@echo off
rem Builds and uploads ONLY hardware_tests/straight_test to the StampC3 on COM3, then verifies flash.
cd /d "%~dp0"
set "ESPTOOL=%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py"
set "B=.pio\build\straight_test"
(
echo ==== %DATE% %TIME%
pio run -d . -e straight_test -t upload --upload-port COM3
echo UPLOAD_EXIT=%ERRORLEVEL%
echo ==== verify
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 verify_flash 0x0 %B%\bootloader.bin 0x8000 %B%\partitions.bin 0x10000 %B%\firmware.bin
echo VERIFY_EXIT=%ERRORLEVEL%
echo DONE
) > flash_log.txt 2>&1
