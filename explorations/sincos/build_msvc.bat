@echo off
rem Builds and runs the sin/cos explorations with MSVC (release): the speed benchmark, then the
rem accuracy test. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\sincos\build_msvc.bat
rem Output goes to build\sincos, with an asm listing per program (<source>.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\sincos
set flags=-nologo -std:c++17 -fp:precise -O2 -arch:AVX2 -EHsc -DNDEBUG -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%sincos_bench.cpp" -Fe:sincos_bench.exe || goto fail
cl %flags% "%here%accuracy.cpp" -Fe:accuracy.exe || goto fail
"%out%\sincos_bench.exe" || goto fail
"%out%\accuracy.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
