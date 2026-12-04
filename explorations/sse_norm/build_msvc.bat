@echo off
rem Builds and runs the sse4 / sse2 norm check and the norm speed comparison with MSVC (release).
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\sse_norm\build_msvc.bat
rem Output goes to build\sse_norm, with asm listings.
setlocal
set here=%~dp0
set out=%here%..\..\build\sse_norm
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
for %%p in (SSE4 SSE2) do (
  cl %flags% -DVECMATH_%%p -DVECMATH_DOUBLE "%here%exact.cpp" -Fe:exact-%%p.exe -Fo:exact-%%p.obj -Faexact-%%p.asm || goto fail
  "%out%\exact-%%p.exe" || goto fail
)
cl %flags% -arch:AVX2 "%here%speed.cpp" -Fe:speed.exe || goto fail
"%out%\speed.exe"
popd
exit /b 0

:fail
popd
exit /b 1
