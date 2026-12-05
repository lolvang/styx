@echo off
rem Benchmarks generated programs of mixed operations for every SIMD level against scalar code with
rem MSVC (release builds; DEBUG: debug builds, -Od -MTd) and prints the comparison; see mixed.cpp.
rem Run from a Developer Command Prompt (cl on PATH), from any folder:
rem   benchmarks\mixed\build_msvc.bat [DEBUG] [FAST_TRIG] [FAST_NORM] [FAST_SIMD] [NO_FAST_TRIG] [NO_FAST_NORM]
rem     (FAST_SIMD turns on FAST_TRIG and FAST_NORM; NO_X defines VECMATH_X=0, which keeps X off even
rem     with FAST_SIMD)
rem Each level is built with the -arch switch of the oldest CPU it runs on (v1 and v2: none, avx:
rem AVX, v3: AVX2, v4: AVX512), next to a scalar build with the same switch. A level this CPU lacks
rem is skipped when it runs. Output goes to build\bench\mixed (mixed_programs.inl is generated
rem there).
setlocal
set here=%~dp0
set root=%here%..\..
set out=%root%\build\bench\mixed
set flags=-nologo -std:c++17 -fp:precise -Oi -EHsc -W4 -wd4201 -wd4100 -wd4189 -wd4505
rem release: compare (and the generator); bench_opt: the timed programs (DEBUG: -Od -MTd)
set release=-O2 -DNDEBUG
set bench_opt=%release%
set title_note=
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
) else (
  echo unknown option %~1
  exit /b 1
)
shift
goto args
:args_done
if not exist "%out%" mkdir "%out%"
pushd "%out%"
cl %flags% %release% "%root%\benchmarks\simd_paths\compare.cpp" -Fe:compare.exe || goto fail
cl %flags% %release% "%here%generate.cpp" -Fe:generate.exe || goto fail
"%out%\generate.exe" "%out%\mixed_programs.inl" || goto fail

call :bench V1 SSE2 || goto fail
call :bench V2 SSE2 || goto fail
call :bench AVX AVX || goto fail
call :bench V3 AVX2 || goto fail
call :bench V4 AVX512 || goto fail
call :bench SCALAR SSE2 || goto fail
call :bench SCALAR AVX || goto fail
call :bench SCALAR AVX2 || goto fail
call :bench SCALAR AVX512 || goto fail
"%out%\compare.exe" --title "Mixed programs. SIMD levels built with each level's own -arch switch, scalar code with the same switch%title_note%" ^
  "%out%\V1-SSE2.txt" "%out%\SCALAR-SSE2.txt" "%out%\V2-SSE2.txt" "%out%\SCALAR-SSE2.txt" ^
  "%out%\AVX-AVX.txt" "%out%\SCALAR-AVX.txt" "%out%\V3-AVX2.txt" "%out%\SCALAR-AVX2.txt" ^
  "%out%\V4-AVX512.txt" "%out%\SCALAR-AVX512.txt"
popd
exit /b 0

rem :bench <level> <arch>: builds and runs mixed for the level with the arch's -arch switch.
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
cl %flags% %bench_opt% %arch_flag% -bigobj -DVECMATH_%1 -I"%out%" "%here%mixed.cpp" -Fe:mixed-%1-%2.exe -Fo:mixed-%1-%2.obj || exit /b 1
"%out%\mixed-%1-%2.exe" > "%out%\%1-%2.txt" || exit /b 1
exit /b 0

:fail
popd
exit /b 1
