@echo off
rem Builds and runs the mat3 * vec3 / vec3 * mat3 check with MSVC (release), on the v3, avx, v1
rem and scalar CPU levels. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\mat3_mul_vec\build_msvc.bat
rem Output goes to build\mat3_mul_vec, with asm listings (exact-*.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\mat3_mul_vec
set flags=-nologo -std:c++17 -fp:precise -O2 -arch:AVX2 -EHsc -DNDEBUG -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% -DVECMATH_V3 "%here%exact.cpp" -Fe:exact-v3.exe -Faexact-v3.asm || goto fail
"%out%\exact-v3.exe" || goto fail
cl %flags% -DVECMATH_AVX "%here%exact.cpp" -Fe:exact-avx.exe -Faexact-avx.asm || goto fail
"%out%\exact-avx.exe" || goto fail
cl %flags% -DVECMATH_V1 "%here%exact.cpp" -Fe:exact-v1.exe -Faexact-v1.asm || goto fail
"%out%\exact-v1.exe" || goto fail
cl %flags% -DVECMATH_SCALAR "%here%exact.cpp" -Fe:exact-scalar.exe -Faexact-scalar.asm || goto fail
"%out%\exact-scalar.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
