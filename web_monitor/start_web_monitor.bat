@echo off
cd /d "%~dp0"
echo ============================================================
echo   QuadX FC ESP32-S3 - Web Monitor (USB UART + Wi-Fi)
echo   Mo trinh duyet Chrome/Edge tai: http://localhost:8080/
echo   Nhan Ctrl+C trong cua so nay de dung server.
echo ============================================================
start "" /min cmd /c "ping -n 2 127.0.0.1 >nul & start http://localhost:8080/"
python -m http.server 8080 --bind 127.0.0.1
if errorlevel 1 (
  py -m http.server 8080 --bind 127.0.0.1
)
pause
