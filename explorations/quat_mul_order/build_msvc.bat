@echo off
rem Builds and runs the quat product order accuracy exploration with MSVC (release). Run from a
rem Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\quat_mul_order\build_msvc.bat
rem Output goes to build\quat_mul_order.
setlocal
set here=%~dp0
set out=%here%..\..\build\quat_mul_order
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
