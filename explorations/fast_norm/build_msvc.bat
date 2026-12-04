@echo off
rem Builds and runs the VECMATH_FAST_NORM accuracy check with MSVC (release), on the sse4 and sse2
rem paths. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\fast_norm\build_msvc.bat
rem Output goes to build\fast_norm, with asm listings (accuracy-SSE4.asm, accuracy-SSE2.asm).
rem The other programs here (variants, soft_sqrt, divider) are clang/gcc only: use zig build.
setlocal
set here=%~dp0
set out=%here%..\..\build\fast_norm
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -FAs -DVECMATH_DOUBLE -DVECMATH_FAST_NORM
if not exist "%out%" mkdir "%out%"
pushd "%out%"
for %%p in (SSE4 SSE2) do (
  cl %flags% -DVECMATH_%%p "%here%accuracy.cpp" -Fe:accuracy-%%p.exe -Fo:accuracy-%%p.obj -Faaccuracy-%%p.asm || goto fail
  "%out%\accuracy-%%p.exe" || goto fail
)
popd
exit /b 0

:fail
popd
exit /b 1
