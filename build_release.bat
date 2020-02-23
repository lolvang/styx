@echo off

rem set lib_p=/LIBPATH:../lib/freeglut/lib/x64 /LIBPATH:../lib/physx/physx-3.3/lib/Win64/VS2013
set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0 -DNDEBUG
rem set cdefines=%cdefines% -DUSE_FAST_INTS
set ccf=-MT -nologo -fp:precise  -Oi -Ot -Oy -Ob2 -GF -Gy -Gv -W4 
set ccf=%ccf%  -wd4201 -wd4100 -wd4189 -wd4505  %cdefines% 


set ccfm=%ccf% -GR- /EHa- -GL
set ccft=%ccf% -EHsc -wd4702


set clf= -opt:ref %lib_p%
set clf=%clf% kernel32.lib
set clfm=%clf% -incremental:no
set clft=%clf%


IF NOT EXIST build mkdir build
pushd build
del *.pdb > NUL 2> NUL
REM 64-bit build


rem BUILD TEST EXECUTABLE IN TWO STEPS TO SPEED UP REBUILDS 
rem and linking them to avoid buidling all of catch each time
cl %ccft% /c ..\test\tests.cpp /link %clft% 
cl %ccft% /c ..\src\util\random.cpp /link %clft%
cl %ccft% /c ..\src\util\timer.cpp /link %clft%
LINK tests.obj random.obj timer.obj /OUT:tests.exe


tests
popd
