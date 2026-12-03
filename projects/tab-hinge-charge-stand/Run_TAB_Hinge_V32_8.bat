@echo off
cd /d "%~dp0"
py -3.13 TAB_Hinge_Viewer_V32_8.py
if errorlevel 1 pause
