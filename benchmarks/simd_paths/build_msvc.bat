@echo off
rem Benchmarks every SIMD level against scalar code with MSVC (release builds; DEBUG:
rem debug builds, -Od -MTd) and prints the comparison;
rem see simd_paths.cpp. Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   benchmarks\simd_paths\build_msvc.bat [LIB_ARCH [SCALAR_ARCH]] [DEBUG] [FAST_TRIG] [FAST_NORM] [FAST_SIMD]
rem     [NO_FAST_TRIG] [NO_FAST_NORM]   (FAST_SIMD turns on FAST_TRIG and FAST_NORM; NO_X defines
rem     VECMATH_X=0, which keeps X off even with FAST_SIMD)
rem Without an arch, each level is built with the -arch switch of the oldest CPU it runs on (v1
rem and v2: none, avx: AVX, v3: AVX2, v4: AVX512), next to a scalar build with the same switch:
rem the fair pair. LIB_ARCH builds every level with one switch instead, SCALAR_ARCH (default
rem LIB_ARCH) the scalar code: SSE2 (no -arch switch), AVX, AVX2 or AVX512. MSVC compiles every
rem level for any -arch. A level this CPU lacks is skipped when it runs. Output goes to
rem build\bench\simd_paths, with an asm listing per build (bench-<level>-<arch>.asm; search it for
rem the BENCH source line).
setlocal
set here=%~dp0
set root=%here%..\..
set out=%root%\build\bench\simd_paths
set flags=-nologo -std:c++17 -fp:precise -Oi -EHsc -W4 -wd4201 -wd4100 -wd4189 -wd4505
rem release: compare (and the generator); bench_opt: the timed programs (DEBUG: -Od -MTd)
set release=-O2 -DNDEBUG
set bench_opt=%release%
set title_note=
set lib_arch=
set scalar_arch=
:args
if "%~1"=="" goto args_done
if /i "%~1"=="DEBUG" (
  set bench_opt=-Od -MTd
  set title_note=, debug builds ^(-Od^)
) else if /i "%~1"=="FAST_TRIG" (
  set flags=%flags% -DVECMATH_FAST_TRIG
) else if /i "%~1"=="FAST_NORM" (
  set flags=%flags% -DVECMATH_FAST_NORM
) else if /i "%~1"=="NO_FAST_TRIG" (
  set flags=%flags% -DVECMATH_FAST_TRIG=0
) else if /i "%~1"=="NO_FAST_NORM" (
  set flags=%flags% -DVECMATH_FAST_NORM=0
) else if /i "%~1"=="FAST_SIMD" (
  set flags=%flags% -DVECMATH_FAST_SIMD
) else if not defined lib_arch (
  set lib_arch=%~1
) else (
  set scalar_arch=%~1
)
shift
goto args
:args_done
if defined lib_arch if not defined scalar_arch set scalar_arch=%lib_arch%
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% %release% "%here%compare.cpp" -Fe:compare.exe || goto fail
if defined lib_arch goto chosen_arch

rem Fair pairs: each level and its scalar code with the level's own -arch switch.
call :bench V1 SSE2 || goto fail
call :bench V2 SSE2 || goto fail
call :bench AVX AVX || goto fail
call :bench V3 AVX2 || goto fail
call :bench V4 AVX512 || goto fail
call :bench SCALAR SSE2 || goto fail
call :bench SCALAR AVX || goto fail
call :bench SCALAR AVX2 || goto fail
call :bench SCALAR AVX512 || goto fail
"%out%\compare.exe" --title "SIMD levels built with each level's own -arch switch, scalar code with the same switch%title_note%" ^
  "%out%\V1-SSE2.txt" "%out%\SCALAR-SSE2.txt" "%out%\V2-SSE2.txt" "%out%\SCALAR-SSE2.txt" ^
  "%out%\AVX-AVX.txt" "%out%\SCALAR-AVX.txt" "%out%\V3-AVX2.txt" "%out%\SCALAR-AVX2.txt" ^
  "%out%\V4-AVX512.txt" "%out%\SCALAR-AVX512.txt"
popd
exit /b 0

:chosen_arch
call :bench V1 %lib_arch% || goto fail
call :bench V2 %lib_arch% || goto fail
call :bench AVX %lib_arch% || goto fail
call :bench V3 %lib_arch% || goto fail
call :bench V4 %lib_arch% || goto fail
call :bench SCALAR %scalar_arch% || goto fail
set s="%out%\SCALAR-%scalar_arch%.txt"
"%out%\compare.exe" --title "SIMD levels built for %lib_arch%, scalar code built for %scalar_arch%%title_note%" ^
  "%out%\V1-%lib_arch%.txt" %s% "%out%\V2-%lib_arch%.txt" %s% "%out%\AVX-%lib_arch%.txt" %s% ^
  "%out%\V3-%lib_arch%.txt" %s% "%out%\V4-%lib_arch%.txt" %s%
popd
exit /b 0

rem :bench <level> <arch>: builds and runs simd_paths for the level with the arch's -arch switch.
:bench
set arch_flag=
if /i "%2"=="SSE2" (
  set arch_flag=
) else if /i "%2"=="AVX" (
  set arch_flag=-arch:AVX
) else if /i "%2"=="AVX2" (
  set arch_flag=-arch:AVX2
) else if /i "%2"=="AVX512" (
  set arch_flag=-arch:AVX512
) else (
  echo unknown arch %2: use SSE2, AVX, AVX2 or AVX512
  exit /b 1
)
cl %flags% %bench_opt% %arch_flag% -DVECMATH_%1 "%here%simd_paths.cpp" -Fe:bench-%1-%2.exe -Fo:bench-%1-%2.obj -FAs -Fabench-%1-%2.asm || exit /b 1
"%out%\bench-%1-%2.exe" > "%out%\%1-%2.txt" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
