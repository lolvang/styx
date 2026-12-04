@echo off
rem Builds and runs the mat2f a + b / a - b / += / -= check with MSVC (release), on the sse4, sse2
rem and float paths. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\mat2_add\build_msvc.bat
rem Output goes to build\mat2_add, with asm listings (exact-*.asm).
setlocal
set here=%~dp0
set out=%here%..\..\build\mat2_add
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -FAs -DVECMATH_DOUBLE
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% -DVECMATH_SSE4 "%here%exact.cpp" -Fe:exact-sse4.exe -Faexact-sse4.asm || goto fail
"%out%\exact-sse4.exe" || goto fail
cl %flags% -DVECMATH_SSE2 "%here%exact.cpp" -Fe:exact-sse2.exe -Faexact-sse2.asm || goto fail
"%out%\exact-sse2.exe" || goto fail
cl %flags% -DVECMATH_FLOAT "%here%exact.cpp" -Fe:exact-float.exe -Faexact-float.asm || goto fail
"%out%\exact-float.exe" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
