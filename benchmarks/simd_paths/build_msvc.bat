@echo off
rem Benchmarks every SIMD path with MSVC (release) and prints the comparison; see simd_paths.cpp.
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   benchmarks\simd_paths\build_msvc.bat [LIB_ARCH [SCALAR_ARCH]] [FAST_TRIG] [FAST_NORM]
rem LIB_ARCH is the instruction set the SIMD paths' builds may use, SCALAR_ARCH the one for the
rem scalar build: SSE2 (no -arch switch), AVX, AVX2 or AVX512; both default to AVX2. MSVC compiles
rem every level for any -arch. The V3, AVX, V1 and SCALAR level builds cover all six paths (sse4
rem comes from V3). Output goes to build\bench\simd_paths, with an asm listing per build
rem (bench-<level>.asm; search it for the BENCH source line).
setlocal
set here=%~dp0
set root=%here%..\..
set out=%root%\build\bench\simd_paths
set flags=-nologo -std:c++17 -fp:precise -O2 -Oi -EHsc -W4 -wd4201 -wd4100 -wd4189 -wd4505 -DNDEBUG
set lib_arch=
set scalar_arch=
:args
if "%~1"=="" goto args_done
if /i "%~1"=="FAST_TRIG" (
  set flags=%flags% -DVECMATH_FAST_TRIG
) else if /i "%~1"=="FAST_NORM" (
  set flags=%flags% -DVECMATH_FAST_NORM
) else if not defined lib_arch (
  set lib_arch=%~1
) else (
  set scalar_arch=%~1
)
shift
goto args
:args_done
if not defined lib_arch set lib_arch=AVX2
if not defined scalar_arch set scalar_arch=%lib_arch%
call :arch_flag %lib_arch% lib_flag || goto fail
call :arch_flag %scalar_arch% scalar_flag || goto fail
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% "%here%compare.cpp" -Fe:compare.exe || goto fail
call :bench V3 "%lib_flag%" || goto fail
call :bench AVX "%lib_flag%" || goto fail
call :bench V1 "%lib_flag%" || goto fail
call :bench SCALAR "%scalar_flag%" || goto fail
"%out%\compare.exe" --title "SIMD levels built for %lib_arch%, scalar code built for %scalar_arch%" "%out%\V3.txt" "%out%\AVX.txt" "%out%\V1.txt" --scalar "%out%\SCALAR.txt"
popd
exit /b 0

rem :arch_flag <arch> <variable>: sets the variable to the -arch switch for the arch name.
:arch_flag
if /i "%1"=="SSE2" set %2=& exit /b 0
if /i "%1"=="AVX" set %2=-arch:AVX& exit /b 0
if /i "%1"=="AVX2" set %2=-arch:AVX2& exit /b 0
if /i "%1"=="AVX512" set %2=-arch:AVX512& exit /b 0
echo unknown arch %1: use SSE2, AVX, AVX2 or AVX512
exit /b 1

:bench
cl %flags% %~2 -DVECMATH_%1 "%here%simd_paths.cpp" -Fe:bench-%1.exe -Fo:bench-%1.obj -FAs -Fabench-%1.asm || exit /b 1
"%out%\bench-%1.exe" > "%out%\%1.txt" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
