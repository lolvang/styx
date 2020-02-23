
@echo off




rem set lib_p=/LIBPATH:../lib/freeglut/lib/x64 /LIBPATH:../lib/physx/physx-3.3/lib/Win64/VS2013
set lib_p=
set cdefines=-DFREEGLUT_LIB_PRAGMAS=0 -DNDEBUG
rem set cdefines=%cdefines% -DUSE_FAST_INTS
rem set ccf=-MD -nologo -fp:fast  -O2 -Ox -Oi  -W4 
set ccf=-MD -nologo -fp:precise  -O2 -Ox -Oi  -W4 
set ccf=%ccf%  -wd4201 -wd4100 -wd4189 -wd4505  %cdefines% -I ../lib/include 


set ccfm=%ccf% -Gm- -GR- /EHa- -GL
set ccft=%ccf% -EHsc -wd4702


set clf= -opt:ref %lib_p%
rem set clf=%clf% PhysX3PROFILE_x64.lib PhysX3CommonPROFILE_x64.lib PhysX3ExtensionsPROFILE.lib
rem set clf=%clf% PxTaskPROFILE.lib freeglut.lib opengl32.lib glu32.lib 
set clf=%clf% kernel32.lib
set clfm=%clf% -incremental:no
set clft=%clf%


IF NOT EXIST build mkdir build
pushd build
del *.pdb > NUL 2> NUL
REM 64-bit build


rem BUILDING MAIN EXECUTABLE
rem echo cl %ccfm% ..\src\main.cpp /link %clf% /OUT:styx.exe 
rem cl %ccfm% ..\src\main.cpp /link %clfm% /OUT:styx.exe 




rem BUILD TEST EXECUTABLE IN TWO STEPS TO SPEED UP REBUILDS 
rem and linking them to avoid buidling all of catch each time
cl %ccft% /c ..\test\tests.cpp /link %clft% 
cl %ccft% /c ..\src\util\random.cpp /link %clft%
cl %ccft% /c ..\src\util\timer.cpp /link %clft%
LINK tests.obj random.obj timer.obj /OUT:tests.exe


tests
popd
