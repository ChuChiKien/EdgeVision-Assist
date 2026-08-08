@echo off
echo [1] Kich hoat virtual environment...
call venv\Scripts\activate
echo [2] Lay IP hien tai...
for /f "tokens=2 delims=:" %%a in ('ipconfig ^| findstr /i "IPv4" ^| findstr /v "127.0.0.1"') do (
    set IP=%%a
    goto :found
)
:found
set IP=%IP: =%
echo [3] IP cua laptop: %IP%
echo [4] Khoi dong server...
echo.
echo ==========================================
echo  Server dang chay tai: http://%IP%:8081
echo  ESP32 SERVER_IP = "%IP%"
echo ==========================================
echo.
python server.py
