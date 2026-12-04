@echo off
rem Builds and runs the FMA accuracy exploration with MSVC (release). Run from a Developer Command
rem Prompt (cl on PATH), from any folder:
rem   explorations\fma\build_msvc.bat
rem Output goes to build\fma.
setlocal
set here=%~dp0
set out=%here%..\..\build\fma
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -W4
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%accuracy.cpp" -Fe:accuracy.exe || goto fail
"%out%\accuracy.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
