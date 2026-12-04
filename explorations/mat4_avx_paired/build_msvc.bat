@echo off
rem Builds and runs the exactness check and the speed comparison with MSVC (release) at the avx,
rem v3 and v4 levels, each with the -arch switch of its oldest CPU. A level this CPU lacks fails
rem to run. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\mat4_avx_paired\build_msvc.bat
rem Output goes to build\mat4_avx_paired, with asm listings.
setlocal
set here=%~dp0
set out=%here%..\..\build\mat4_avx_paired
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -W4 -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
call :level avx -arch:AVX || goto fail
call :level v3 -arch:AVX2 || goto fail
call :level v4 -arch:AVX512 || goto fail
popd
exit /b 0

rem :level <name> <arch switch>: builds and runs both programs for the level.
:level
cl %flags% %2 "%here%exact.cpp" -Fe:exact-%1.exe -Fo:exact-%1.obj -Faexact-%1.asm || exit /b 1
cl %flags% %2 "%here%speed.cpp" -Fe:speed-%1.exe -Fo:speed-%1.obj -Faspeed-%1.asm || exit /b 1
echo == %1
"%out%\exact-%1.exe" || exit /b 1
"%out%\speed-%1.exe"
exit /b 0

:fail
popd
exit /b 1
