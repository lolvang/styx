@echo off

rem quom src/styx.h single_headers/styx.h
rem -D_LIB -DFREEGLUT_STATIC
set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0 -D_WIN32=1
rem set cdefines=%cdefines% -DUSE_FAST_INTS
rem Optional SIMD sets, trig and norm modes:
rem   build_debug.bat [SSE4^|SSE2^|FLOAT] [AVX2^|AVX^|DOUBLE] [FAST_TRIG] [FAST_NORM]   (default SSE4 AVX2, quality trig, exact norm)
if not "%~1"=="" set cdefines=%cdefines% -DVECMATH_%~1
if not "%~2"=="" set cdefines=%cdefines% -DVECMATH_%~2
if not "%~3"=="" set cdefines=%cdefines% -DVECMATH_%~3
if not "%~4"=="" set cdefines=%cdefines% -DVECMATH_%~4
set ccf= -MTd -nologo -std:c++17 -fp:precise -Od -Oi -Gv -WX -W4 -wd4201 -wd4100 -wd4189 
set ccf= %ccf% -wd4505 -FC -Z7 %cdefines% 

set ccfm=%ccf%  -GR- /EHa- 
set ccft=%ccfm% -EHsc -wd4702 /c

set clf= /DEBUG -opt:ref %lib_p%
set clf=%clf% kernel32.lib
set clf=%clf%  -ignore:4099
set clfm=%clf% -incremental:no -PDB:styx.pdb
set clft=%clf% -PDB:tests.pdb

IF NOT EXIST build mkdir build
pushd build
del *.pdb > NUL 2> NUL
REM 64-bit build


cl %ccft% /c ..\test\tests.cpp 

LINK tests.obj  /OUT:tests.exe %clft%

tests
popd
