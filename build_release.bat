@echo off

rem quom src/styx.h single_headers/styx.h

set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0 -DNDEBUG -D_WIN32
rem set cdefines=%cdefines% -DUSE_FAST_INTS
rem Optional CPU level, trig, norm and SIMD modes:
rem   build_release.bat [V3^|V4^|AVX^|V2^|V1^|SCALAR] [FAST_TRIG] [FAST_NORM] [FAST_SIMD] [NO_FAST_TRIG] [NO_FAST_NORM]
rem   (default V3, quality trig, exact norm, bit-identical SIMD; FAST_SIMD turns on FAST_TRIG and
rem   FAST_NORM; NO_X defines VECMATH_X=0, which keeps X off even with FAST_SIMD)
rem The level picks the SIMD code (see src/vecmath/vecmath.h); no -arch switch is added, MSVC
rem compiles every level for any -arch.
set level=%~1
if not defined level set level=V3
set cdefines=%cdefines% -DVECMATH_%level%
:opts
shift
if "%~1"=="" goto opts_done
set opt=%~1
if /i "%opt:~0,3%"=="NO_" (set cdefines=%cdefines% -DVECMATH_%opt:~3%=0) else (set cdefines=%cdefines% -DVECMATH_%opt%)
goto opts
:opts_done
rem set ccf=-MT -nologo -fp:precise -Oi -Ot -Oy -Ob2 -GF -Gy -Gv -W4 -Zo
set ccf=-MT -nologo -std:c++17 -fp:precise -O2 -Gv -W4 -Zi -Zo
set ccf=%ccf%  -wd4201 -wd4100 -wd4189 -wd4505  %cdefines% 

set ccfm=%ccf% -GR- /EHa- -GL
set ccft=%ccfm% -EHsc -wd4702


set clf= /DEBUG -opt:ref %lib_p%
set clf=%clf% kernel32.lib
set clfm=%clf% -incremental:no
set clft=%clf% -PDB:tests.pdb

IF NOT EXIST build mkdir build
pushd build
del *.pdb > NUL 2> NUL
REM 64-bit build

cl %ccft% /c ..\test\tests.cpp 


LINK tests.obj /LTCG /OUT:tests.exe %clft%

tests
popd
