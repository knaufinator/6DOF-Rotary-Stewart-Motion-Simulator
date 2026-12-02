@echo off
title 6DOF Rig - try the new app (APP48: the real functions, simulated rig controller)
rem Python from PATH (or set PY before starting); try_it.py is next to this file.
if not defined PY set "PY=python"
"%PY%" -I "%~dp0try_it.py" %*
echo.
pause
