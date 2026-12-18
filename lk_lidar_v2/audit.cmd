@echo off
setlocal
if exist "%~dp0results\bag_tools\rosbags" set "PYTHONPATH=%~dp0results\bag_tools;%PYTHONPATH%"
set "PYTHONUTF8=1"
python -B -m lk_lidar_v2.bag %*
exit /b %errorlevel%
