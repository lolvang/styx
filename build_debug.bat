@echo off

rem quom src/styx.h single_headers/styx.h
rem -D_LIB -DFREEGLUT_STATIC
set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0
rem set cdefines=%cdefines% -DUSE_FAST_INTS
set ccf= -MTd -nologo -fp:precise -Od -Oi -Gv -WX -W4 -wd4201 -wd4100 -wd4189 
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

cl %ccft% /c ..\test\tests.cpp /link %clft% 
cl %ccft% /c ..\src\util\random.cpp /link %clft%
cl %ccft% /c ..\src\util\timer.cpp /link %clft%
LINK tests.obj random.obj timer.obj /OUT:tests.exe

tests
popd
