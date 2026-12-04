@echo off
rem Builds and runs the mat4 (double) alignment comparison with MSVC (release) at the v4 and v3
rem levels, each with the -arch switch of its oldest CPU. v4 needs AVX-512. Run from a Developer
rem Command Prompt (cl on PATH), from any folder:
rem   explorations\mat4_align\build_msvc.bat
rem Output goes to build\mat4_align, with asm listings.
setlocal
set here=%~dp0
set out=%here%..\..\build\mat4_align
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -W4 -wd4201 -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% -arch:AVX512 -DVECMATH_V4 "%here%align.cpp" -Fe:align-V4.exe -Fo:align-V4.obj -Faalign-V4.asm || goto fail
echo v4
"%out%\align-V4.exe"
cl %flags% -arch:AVX2 -DVECMATH_V3 "%here%align.cpp" -Fe:align-V3.exe -Fo:align-V3.obj -Faalign-V3.asm || goto fail
echo v3
"%out%\align-V3.exe"
popd
exit /b 0

:fail
popd
exit /b 1
