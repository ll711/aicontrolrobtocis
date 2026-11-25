@echo off
rem Read-only probe. No upload, no serial traffic.
cd /d "%~dp0"
(
echo ==== where
where pio python py
echo ==== python pyserial
python -c "import sys,serial;print(sys.executable, sys.version.split()[0], 'pyserial', serial.__version__)"
echo ==== py pyserial
py -c "import sys,serial;print(sys.executable, sys.version.split()[0], 'pyserial', serial.__version__)"
echo ==== pio python
for /f "delims=" %%i in ('where pio') do echo %%i
echo ==== calibration report search D:\Github
dir /s /b "D:\Github\*DYNAMICS_CALIBRATION*" "D:\Github\*CONTROL_ANALYSIS*"
echo ==== esptool
dir /b "%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py"
echo DONE
) > host_probe.txt 2>&1
