@echo off
rem Builds and runs the avx / avx2 vec4 and quat dot, len and norm check with MSVC (release). Run
rem from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\avx_vec4_dot\build_msvc.bat
rem Output goes to build\avx_vec4_dot, with asm listings (exact-*.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\avx_vec4_dot
set flags=-nologo -std:c++17 -fp:precise -O2 -arch:AVX2 -EHsc -DNDEBUG -FAs -DVECMATH_SSE4
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% -DVECMATH_AVX2 "%here%exact.cpp" -Fe:exact-avx2.exe -Faexact-avx2.asm || goto fail
"%out%\exact-avx2.exe" || goto fail
cl %flags% -DVECMATH_AVX "%here%exact.cpp" -Fe:exact-avx.exe -Faexact-avx.asm || goto fail
"%out%\exact-avx.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
