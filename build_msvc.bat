@echo off
rem build.py with MSVC. See msvc.py.
python "%~dp0msvc.py" %*
exit /b %errorlevel%
