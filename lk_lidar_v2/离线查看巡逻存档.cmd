@echo off
setlocal
cd /d "%~dp0" || exit /b 1
set "PY=D:\Anaconda3\envs\lk\python.exe"
if exist "%PY%" goto run
set "PY=python"
python -c "import sys; sys.exit(sys.version_info < (3,10))" >nul 2>nul && goto run
py -3 -c "import sys; sys.exit(sys.version_info < (3,10))" >nul 2>nul || goto missing
py -3 -B -X utf8 -u -m lk_lidar_v2.mapping.desktop --history
goto done
:run
"%PY%" -B -X utf8 -u -m lk_lidar_v2.mapping.desktop --history
:done
if errorlevel 1 pause
exit /b
:missing
echo Python 3.10+ is required.
pause
exit /b 1
