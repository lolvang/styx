@echo off

rem -D_LIB -DFREEGLUT_STATIC
set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0
rem set cdefines=%cdefines% -DUSE_FAST_INTS

set ccf= -MDd -nologo -fp:precise -Od -Oi -WX -W4 -wd4201 -wd4100 -wd4189 
set ccf= %ccf% -wd4505 -FC -Z7 %cdefines% -I ../lib/include

set ccfm=%ccf% -Gm- -GR- /EHa- 
set ccft=%ccf% -EHsc -wd4702 /c

set clf= /DEBUG -opt:ref %lib_p%
set clf=%clf% kernel32.lib
set clf=%clf%  -ignore:4099
set clfm=%clf% -incremental:no -PDB:styx.pdb
set clft=%clf% -PDB:tests.pdb

IF NOT EXIST build mkdir build
pushd build
del *.pdb > NUL 2> NUL
REM 64-bit build

rem BUILDING MAIN EXECUTABLE
rem echo cl %ccfm% ..\src\main.cpp /link %clf% /OUT:styx.exe 
rem cl %ccfm% ..\src\main.cpp /link %clfm% /OUT:styx.exe 

cl %ccft% /c ..\test\tests.cpp /link %clft% 
cl %ccft% /c ..\src\util\random.cpp /link %clft%
cl %ccft% /c ..\src\util\timer.cpp /link %clft%
LINK tests.obj random.obj timer.obj /OUT:tests.exe

tests
popd

