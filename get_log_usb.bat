@echo off
cd /d "%~dp0"
python get_log_usb.py
if errorlevel 1 (
  py get_log_usb.py
)
pause
