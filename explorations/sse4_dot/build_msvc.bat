@echo off
rem Builds and runs the sse4 dot check with MSVC (release). Run from a Developer Command Prompt
rem (cl on PATH), from any folder:
rem   explorations\sse4_dot\build_msvc.bat
rem Output goes to build\sse4_dot, with an asm listing (exact.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\sse4_dot
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -FAs -DVECMATH_SSE4 -DVECMATH_DOUBLE
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%exact.cpp" -Fe:exact.exe || goto fail
"%out%\exact.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
