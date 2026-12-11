@echo off
setlocal
cd /d "%~dp0"
"D:\Anaconda\envs\ep\python.exe" -u src\06_pid_track.py
echo.
echo 循迹程序已退出，请确认车辆已经停车。
pause
