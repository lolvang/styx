@echo off
rem Builds and runs the double vector check with MSVC (release) at v2, v1 and the scalar level.
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   explorations\double_sse\build_msvc.bat
rem Output goes to build\double_sse, with asm listings.
setlocal
set here=%~dp0
set out=%here%..\..\build\double_sse
set flags=-nologo -std:c++17 -fp:precise -O2 -EHsc -DNDEBUG -W4 -wd4201 -FAs
if not exist "%out%" mkdir "%out%"
pushd "%out%"
call :exact V2 || goto fail
call :exact V1 || goto fail
call :exact SCALAR || goto fail
popd
exit /b 0

rem :exact <level>: builds and runs the check for the level.
:exact
cl %flags% -DVECMATH_%1 "%here%exact.cpp" -Fe:exact-%1.exe -Fo:exact-%1.obj -Faexact-%1.asm || exit /b 1
"%out%\exact-%1.exe" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
