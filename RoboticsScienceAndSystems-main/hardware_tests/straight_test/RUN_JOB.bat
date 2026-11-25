@echo off
rem Runs the host logger with the arguments in jobs\job_args.txt (one per line).
cd /d "%~dp0"
set PYTHONIOENCODING=utf-8
set PYTHONUNBUFFERED=1
python host\straight_test_host.py @jobs\job_args.txt > jobs\job_output.txt 2>&1
echo EXIT=%ERRORLEVEL% >> jobs\job_output.txt
echo JOB_DONE >> jobs\job_output.txt
