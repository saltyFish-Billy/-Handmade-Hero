@echo off
set CommonCompileFlags=-MT -MP -nologo -GR- -Od -Oi -EHsc -WX -W4 -wd4201 -wd4100 -wd4189 -DHANDMADE_INTERNAL=1 -DHANDMADE_SLOW=1 -DHANDMADE_WIN32=1 -FC -Zi -std:c++20
set CommonLinkerFlags=-opt:ref user32.lib Gdi32.lib winmm.lib
REM TODO - can we just build both 32/64 with one exe?

IF NOT  EXIST ..\..\build mkdir ..\..\build
pushd ..\..\build
if /i "%~1"=="game" goto BuildGameOnly

cl %CommonCompileFlags% -Fmhandmade.map ..\handmadehero\code\handmade.cpp /LD /link %CommonLinkerFlags% -incremental:no -out:handmade.dll -pdb:handmade_%RANDOM%_%RANDOM%.pdb
if errorlevel 1 exit /b 1
cl %CommonCompileFlags% -Fmwin32_handmade.map ..\handmadehero\code\win32_handmade.cpp /link %CommonLinkerFlags% ole32.lib -out:win32_handmade.exe
if errorlevel 1 exit /b 1
popd
exit /b 0

:BuildGameOnly
cl %CommonCompileFlags% -Fmhandmade.map ..\handmadehero\code\handmade.cpp /LD /link %CommonLinkerFlags% -incremental:no -out:handmade.dll -pdb:handmade_%RANDOM%_%RANDOM%.pdb
if errorlevel 1 exit /b 1
popd
