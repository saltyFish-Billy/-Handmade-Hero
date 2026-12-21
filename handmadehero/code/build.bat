@echo off
setlocal
set CommonCompileFlags=-MT -MP -nologo -GR- -Od -Oi -EHsc -WX -W4 -wd4201 -wd4100 -wd4189 -DHANDMADE_INTERNAL=1 -DHANDMADE_SLOW=1 -DHANDMADE_WIN32=1 -FC -Zi -std:c++20
set CommonLinkerFlags=-opt:ref user32.lib Gdi32.lib winmm.lib
REM TODO - can we just build both 32/64 with one exe?

if not exist "%~dp0..\..\build" mkdir "%~dp0..\..\build"
pushd "%~dp0..\..\build" || exit /b 1

rem Give each DLL its own symbols so a debugger can keep the old PDB open.
:ChoosePdb
set "GamePdb=handmade_%RANDOM%_%RANDOM%.pdb"
if exist "%GamePdb%" goto ChoosePdb
rem Keep symbols and assertions. Set HANDMADE_NO_OPT=1 for source-level stepping.
set GameFlags=%CommonCompileFlags:-Od=-O2%
if "%HANDMADE_NO_OPT%"=="1" set GameFlags=%CommonCompileFlags%
cl %GameFlags% -Fmhandmade.map ..\handmadehero\code\handmade.cpp /LD /link %CommonLinkerFlags% -incremental:no -out:handmade.dll -pdb:%GamePdb%
if errorlevel 1 goto BuildFailed
if not exist "%GamePdb%" goto BuildFailed

rem Only prune generated DLL symbols. Retry locked files on the next build.
powershell.exe -NoProfile -NonInteractive -Command "Get-ChildItem -LiteralPath . -File -Filter 'handmade_*_*.pdb' | Where-Object { $_.Name -match '^handmade_[0-9]+_[0-9]+\.pdb$' -and $_.Name -ne $env:GamePdb } | ForEach-Object { try { Remove-Item -LiteralPath $_.FullName -ErrorAction Stop } catch { Write-Warning $_.Exception.Message } }"
if /i "%~1"=="game" goto BuildSucceeded

cl %CommonCompileFlags% -Fmwin32_handmade.map ..\handmadehero\code\win32_handmade.cpp /link %CommonLinkerFlags% ole32.lib d3d11.lib dxgi.lib d3dcompiler.lib -out:win32_handmade.exe
if errorlevel 1 goto BuildFailed
:BuildSucceeded
popd
exit /b 0

:BuildFailed
popd
exit /b 1
