@echo off
rem Read-only: compares the StampC3 flash with the compiled test firmware. Writes nothing.
cd /d "%~dp0"
set "ESPTOOL=%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py"
set "B=.pio\build\straight_test"
(
echo ==== %DATE% %TIME%
certutil -hashfile %B%\firmware.bin SHA256
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 verify_flash 0x0 %B%\bootloader.bin 0x8000 %B%\partitions.bin 0x10000 %B%\firmware.bin
echo VERIFY_EXIT=%ERRORLEVEL%
echo DONE
) > verify_now_log.txt 2>&1
