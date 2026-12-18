@echo off
rem MSVC build: the same steps and options as zig build. See msvc.py.
python "%~dp0msvc.py" %*
exit /b %errorlevel%
