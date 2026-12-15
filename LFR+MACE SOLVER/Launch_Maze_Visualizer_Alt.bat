@echo off
cd /d "%~dp0"
python tools\maze_visualizer.py --alt-white
if errorlevel 1 pause
