@echo off
rem Builds and runs the mat3 * vec3 / vec3 * mat3 check with MSVC (release), on the sse4 + avx2,
rem sse2 + avx and float + double paths. Run from a Developer Command Prompt (cl on PATH), from any
rem folder:
rem   explorations\mat3_mul_vec\build_msvc.bat
rem Output goes to build\mat3_mul_vec, with asm listings (exact-*.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\mat3_mul_vec
set flags=-nologo -std:c++17 -fp:precise -O2 -arch:AVX2 -EHsc -DNDEBUG -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% -DVECMATH_SSE4 -DVECMATH_AVX2 "%here%exact.cpp" -Fe:exact-sse4-avx2.exe -Faexact-sse4-avx2.asm || goto fail
"%out%\exact-sse4-avx2.exe" || goto fail
cl %flags% -DVECMATH_SSE2 -DVECMATH_AVX "%here%exact.cpp" -Fe:exact-sse2-avx.exe -Faexact-sse2-avx.asm || goto fail
"%out%\exact-sse2-avx.exe" || goto fail
cl %flags% -DVECMATH_FLOAT -DVECMATH_DOUBLE "%here%exact.cpp" -Fe:exact-float-double.exe -Faexact-float-double.asm || goto fail
"%out%\exact-float-double.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
