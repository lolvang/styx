@echo off
rem Builds and runs the mat4f check on every CPU level, the a * b speed comparison and the
rem alignment comparison with MSVC (release), each level with the -arch switch of its oldest CPU.
rem A level this CPU lacks fails to run, and the speed and alignment comparisons need AVX-512.
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\mat4f_avx\build_msvc.bat
rem Output goes to build\mat4f_avx, with asm listings.
setlocal
set here=%~dp0
set out=%here%..\..\build\mat4f_avx
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -W4 -wd4201 -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
call :exact V4 -arch:AVX512 || goto fail
call :exact V3 -arch:AVX2 || goto fail
call :exact AVX -arch:AVX || goto fail
call :exact V2 || goto fail
call :exact V1 || goto fail
call :exact SCALAR || goto fail
cl %flags% -arch:AVX512 "%here%speed.cpp" -Fe:speed.exe -Fo:speed.obj -Faspeed.asm || goto fail
"%out%\speed.exe"
cl %flags% -arch:AVX512 -DVECMATH_V4 "%here%align.cpp" -Fe:align.exe -Fo:align.obj -Faalign.asm || goto fail
"%out%\align.exe"
popd
exit /b 0

rem :exact <level> [arch switch]: builds and runs the check for the level.
:exact
cl %flags% %2 -DVECMATH_%1 "%here%exact.cpp" -Fe:exact-%1.exe -Fo:exact-%1.obj -Faexact-%1.asm || exit /b 1
"%out%\exact-%1.exe" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
