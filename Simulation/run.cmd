@echo off
rem Runs run.sh in WSL with the same arguments, e.g. run.cmd experiment --world pokrovsk
wsl.exe --cd "%~dp0." -e bash -lc "bash ./run.sh %*"
if errorlevel 1 pause
