@echo off
rem MSVC build: the same steps and options as zig build. See build.py.
python "%~dp0build.py" %*
exit /b %errorlevel%
