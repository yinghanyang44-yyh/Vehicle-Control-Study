@echo off
setlocal
where py >nul 2>nul
if errorlevel 1 goto use_python
py -3 -B "%~dp0tools\update_study.py" %*
exit /b %errorlevel%
:use_python
python -B "%~dp0tools\update_study.py" %*
exit /b %errorlevel%
