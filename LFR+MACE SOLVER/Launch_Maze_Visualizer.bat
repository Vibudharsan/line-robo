@echo off
cd /d "%~dp0"
python tools\maze_visualizer.py
if errorlevel 1 pause
