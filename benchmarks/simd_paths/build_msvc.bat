@echo off
rem Benchmarks every SIMD path with MSVC (release) and prints the comparison; see simd_paths.cpp.
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   benchmarks\simd_paths\build_msvc.bat [FAST_TRIG]
rem Three builds cover all six paths; all are built with -arch:AVX2, so only the implementation
rem differs. Output goes to build\bench\simd_paths.
setlocal
set here=%~dp0
set root=%here%..\..
set out=%root%\build\bench\simd_paths
set flags=-nologo -std:c++17 -fp:precise -O2 -Oi -arch:AVX2 -EHsc -W4 -wd4201 -wd4100 -wd4189 -wd4505 -DNDEBUG
if not "%~1"=="" set flags=%flags% -DVECMATH_%~1
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%compare.cpp" -Fe:compare.exe || goto fail
call :bench SSE4 AVX2 || goto fail
call :bench SSE2 AVX || goto fail
call :bench FLOAT DOUBLE || goto fail
"%out%\compare.exe" "%out%\SSE4-AVX2.txt" "%out%\SSE2-AVX.txt" "%out%\FLOAT-DOUBLE.txt"
popd
exit /b 0

:bench
cl %flags% -DVECMATH_%1 -DVECMATH_%2 "%here%simd_paths.cpp" -Fe:bench-%1-%2.exe -Fo:bench-%1-%2.obj || exit /b 1
"%out%\bench-%1-%2.exe" > "%out%\%1-%2.txt" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
