@echo off
rem Starts the simulation from Windows: runs run.sh in WSL (the default distribution,
rem e.g. Ubuntu) in this folder. Double-click it, or from a terminal:
rem   run.cmd                   Gazebo window + everything
rem   run.cmd --headless        without the Gazebo window (saves GPU/CPU)
rem   run.cmd --world teuge     real terrain: teuge, pokrovsk, aau
rem   run.cmd --bag             record a rosbag of the flight (logs\bag_*)
rem   run.cmd stop / shell / logs / scenario / evaluate   (see run.sh)
wsl.exe --cd "%~dp0." -e bash -lc "bash ./run.sh %*"
if errorlevel 1 pause
