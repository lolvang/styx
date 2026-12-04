@echo off
rem Builds and runs the mat4 determinant accuracy exploration with MSVC (release). Run from a
rem Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\mat4_determinant\build_msvc.bat
rem Output goes to build\mat4_determinant, with an asm listing (accuracy.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\mat4_determinant
set flags=-nologo -std:c++17 -fp:precise -O2 -arch:AVX -EHsc -DNDEBUG -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%accuracy.cpp" -Fe:accuracy.exe || goto fail
"%out%\accuracy.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
