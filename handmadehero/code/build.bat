@echo off
IF NOT  EXIST ..\..\build mkdir ..\..\build
pushd ..\..\build
cd
cl -FC -Zi  ..\handmadehero\code\win32_handmade.cpp user32.lib Gdi32.lib
popd
