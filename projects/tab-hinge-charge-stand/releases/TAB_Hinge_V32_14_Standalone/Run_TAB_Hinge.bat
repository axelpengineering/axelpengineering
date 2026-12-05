@echo off
cd /d "%~dp0"
py -3.13 TAB_Hinge_Viewer_V32_14_Standalone.py %*
if errorlevel 1 pause
