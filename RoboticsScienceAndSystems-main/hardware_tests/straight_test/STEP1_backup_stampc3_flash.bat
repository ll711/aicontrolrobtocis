@echo off
rem Reads the full StampC3 flash twice and verifies it against the chip. Writes nothing to the board.
cd /d "%~dp0"
set "ESPTOOL=%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py"
set PYTHONUNBUFFERED=1
(
echo ==== %DATE% %TIME%
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 flash_id
echo ==== read A
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 read_flash 0 0x400000 backup\stampc3_full_A.bin
echo READ_A_EXIT=%ERRORLEVEL%
echo ==== read B
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 read_flash 0 0x400000 backup\stampc3_full_B.bin
echo READ_B_EXIT=%ERRORLEVEL%
echo ==== verify A against chip
python "%ESPTOOL%" --chip esp32c3 --port COM3 --baud 921600 verify_flash 0 backup\stampc3_full_A.bin
echo VERIFY_EXIT=%ERRORLEVEL%
echo DONE
) > backup\backup_log.txt 2>&1
