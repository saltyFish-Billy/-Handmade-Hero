@echo off

REM TODO - can we just build both 32/64 with one exe?

IF NOT  EXIST ..\..\build mkdir ..\..\build
pushd ..\..\build
cl -MT -Gm- -nologo -GR- -Od -Oi -EHsc -WX -W4 -wd4201 -wd4100 -wd4189  -DHANDMADE_INTERNAL=1 -DHANDMADE_SLOW=1 -DHANDMADE_WIN32=1  -FC -Zi -Fmwin32_handmade.map ..\handmadehero\code\win32_handmade.cpp /link -opt:ref user32.lib Gdi32.lib
popd
