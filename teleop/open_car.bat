@echo off
cd /d "%~dp0"
echo Open http://127.0.0.1:18765/ once SSH is connected. Keep this window open.
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -L 127.0.0.1:18765:127.0.0.1:18765 pi@192.168.149.1
pause
