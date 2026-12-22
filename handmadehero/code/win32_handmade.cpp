/*
  todo: this is not a final platform layer!!!

  -saved game locations
  -getting a handle our own executable file
  -asset loading path
  -threading (launch a thread)
  -Raw Input (support for multiple keyboards)
*/

#include <math.h>
#include <stdint.h>

#include <windows.h>
#include <mmsystem.h>
#include <xinput.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <stdio.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <wrl/client.h>

#include "handmade.h"
#include "win32_handmade.h"
#include "win32_d3d11.h"
#include "win32_wasapi.h"
// todo: Implement sine ourselves


// todo: this is a global varible for now
global_variable bool32 GlobalRunning;
global_variable bool32 GlobalKeyboardResetRequested;
global_variable win32_off_screen_buffer GlobalBackbuffer;
global_variable bool GlobalUseD3D = true;
global_variable bool GlobalToggleDisplay;
global_variable bool GlobalCockpit;

global_variable bool32 GlobalRecordInputRequested;
global_variable bool32 GlobalPlaybackInputRequested;
#if HANDMADE_INTERNAL
global_variable bool32 GlobalShowGrid = true;
global_variable bool32 GlobalShowHUD = true;
#endif
global_variable int64 GlobalPerfCountFrequency;

struct win32_game_code
{
    HMODULE DLL;
    game_initialize *Initialize;
    game_hud_input *HUDInput;
    game_set_background_planning *SetBackgroundPlanning;
    game_update *Update;
    game_render *Render;
    game_get_sound_samples *GetSoundSamples;
    FILETIME DLLLastWriteTime;
    bool32 IsValid;
};

internal GAME_UPDATE(GameUpdateStub)
{
}

internal GAME_RENDER(GameRenderStub)
{
}

internal FILETIME
Win32GetLastWriteTime(const char *Filename)
{
    FILETIME Result = {};
    WIN32_FILE_ATTRIBUTE_DATA Data;
    if(GetFileAttributesExA(Filename, GetFileExInfoStandard, &Data))
    {
        Result = Data.ftLastWriteTime;
    }
    return(Result);
}

internal void
Win32GetExeRelativePath(char *Dest, DWORD DestSize, const char *Filename)
{
    DWORD Length = GetModuleFileNameA(0, Dest, DestSize);
    if(Length && Length < DestSize)
    {
        while(Length && (Dest[Length - 1] != '\\') && (Dest[Length - 1] != '/'))
        {
            --Length;
        }
        DWORD FilenameLength = (DWORD)lstrlenA(Filename);
        if((Length + FilenameLength) < DestSize)
        {
            CopyMemory(Dest + Length, Filename, FilenameLength + 1);
        }
        else
        {
            Dest[0] = 0;
        }
    }
    else
    {
        Dest[0] = 0;
    }
}

internal void
Win32UnloadGameCode(win32_game_code *GameCode)
{
    if(GameCode->DLL)
    {
        if(GameCode->SetBackgroundPlanning) GameCode->SetBackgroundPlanning(false);
        GameCode->SetBackgroundPlanning = nullptr;
        FreeLibrary(GameCode->DLL);
        GameCode->DLL = 0;
    }
    GameCode->IsValid = false;
    GameCode->Initialize = nullptr;
    GameCode->HUDInput = nullptr;
    GameCode->Update = GameUpdateStub;
    GameCode->Render = GameRenderStub;
    GameCode->GetSoundSamples = nullptr;
}

internal void
Win32LoadGameCode(win32_game_code *GameCode, const char *SourceDLLName, const char *TempDLLName)
{
    Win32UnloadGameCode(GameCode);
    char SourceDLLPath[MAX_PATH];
    char TempDLLPath[MAX_PATH];
    Win32GetExeRelativePath(SourceDLLPath, (DWORD)ArrayCount(SourceDLLPath), SourceDLLName);
    Win32GetExeRelativePath(TempDLLPath, (DWORD)ArrayCount(TempDLLPath), TempDLLName);

    if(SourceDLLPath[0] && TempDLLPath[0])
    {
        FILETIME NewDLLWriteTime = Win32GetLastWriteTime(SourceDLLPath);
        if((NewDLLWriteTime.dwLowDateTime || NewDLLWriteTime.dwHighDateTime) &&
           CopyFileA(SourceDLLPath, TempDLLPath, FALSE))
        {
            HMODULE DLL = LoadLibraryA(TempDLLPath);
            if(DLL)
            {
                game_initialize *Initialize =
                    (game_initialize *)GetProcAddress(DLL, "GameInitialize");
                game_update *Update =
                    (game_update *)GetProcAddress(DLL, "GameUpdate");
                game_render *Render =
                    (game_render *)GetProcAddress(DLL, "GameRender");
                game_get_sound_samples *GetSoundSamples =
                    (game_get_sound_samples *)GetProcAddress(DLL, "GameGetSoundSamples");
                if(Initialize && Update && Render && GetSoundSamples)
                {
                    GameCode->DLL = DLL;
                    GameCode->Initialize = Initialize;
                    GameCode->HUDInput = (game_hud_input *)GetProcAddress(DLL, "GameHUDInput");
                    GameCode->Update = Update;
                    GameCode->Render = Render;
                    GameCode->GetSoundSamples = GetSoundSamples;
                    GameCode->DLLLastWriteTime = NewDLLWriteTime;
                    GameCode->SetBackgroundPlanning = (game_set_background_planning *)
                        GetProcAddress(DLL, "GameSetBackgroundPlanning");
                    if(GameCode->SetBackgroundPlanning) GameCode->SetBackgroundPlanning(true);
                    GameCode->IsValid = true;
                }
                else
                {
                    FreeLibrary(DLL);
                }
            }
        }
    }

    if(!GameCode->IsValid)
    {
        OutputDebugStringA("Game DLL load failed; using the stub.\n");
    }
}

// V4 appends the planner to V3. V5 changes the default M command to auto delta-v.
struct win32_recording_prefix
{
    uint32 Magic;
    uint32 Version;
};

struct win32_recording_v2_fields
{
    uint64 PermanentStorageSize;
    uint64 TransientStorageSize;
    uint32 InputSize;
    uint32 FrameCount;
};

struct win32_recording_v3_fields
{
    uint32 StateSize;
    uint32 InputSize;
    uint32 FrameCount;
};

struct win32_input_recording
{
    HANDLE File;
    uint32 FrameCount;
    bool32 IsRecording;
    bool32 IsPlaying;

    game_state InitialState;
    uint32 Version;
    uint32 StateSize, InputSize;
    LARGE_INTEGER FirstInputOffset;
    uint32 TotalTicks;
};

#define WIN32_INPUT_RECORDING_MAGIC 0x48485231 // "HHR1"
#define WIN32_INPUT_RECORDING_VERSION 9

internal bool32
Win32WriteFileData(HANDLE File, void *Data, uint32 Size)
{
    DWORD BytesWritten = 0;
    return(WriteFile(File, Data, Size, &BytesWritten, 0) && (BytesWritten == Size));
}

internal bool32
Win32ReadFileData(HANDLE File, void *Data, uint32 Size)
{
    DWORD BytesRead = 0;
    return(ReadFile(File, Data, Size, &BytesRead, 0) && (BytesRead == Size));
}

internal bool32
Win32WriteRecordingHeader(HANDLE File, uint32 FrameCount)
{
    win32_recording_prefix Prefix = {WIN32_INPUT_RECORDING_MAGIC, WIN32_INPUT_RECORDING_VERSION};
    win32_recording_v3_fields Header = {};
    Header.StateSize = (uint32)sizeof(game_state);
    Header.InputSize = (uint32)sizeof(game_input);
    Header.FrameCount = FrameCount;
    return Win32WriteFileData(File, &Prefix, sizeof(Prefix)) &&
           Win32WriteFileData(File, &Header, sizeof(Header));
}

internal bool32
Win32BeginRecordingInput(win32_input_recording *Recording, game_memory *Memory)
{
    if(!Memory->IsInitialized || !Memory->PermanentStorage ||
       Memory->PermanentStorageSize < sizeof(game_state)) return false;
    bool32 Result = false;
    const char *Filename = "handmade_input_0.hhr";
    HANDLE File = CreateFileA(Filename, GENERIC_READ|GENERIC_WRITE, 0, 0,
                              CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, 0);
    if(File != INVALID_HANDLE_VALUE)
    {
        if(Win32WriteRecordingHeader(File, 0) &&
           Win32WriteFileData(File, Memory->PermanentStorage, (uint32)sizeof(game_state)))
        {
            Recording->File = File;
            Recording->FrameCount = 0;
            Recording->IsRecording = true;
            Result = true;
        }

        if(!Result)
        {
            CloseHandle(File);
        }
    }

    return(Result);
}

internal void
Win32EndRecordingInput(win32_input_recording *Recording)
{
    if(Recording->IsRecording)
    {
        LARGE_INTEGER Start = {};
        if(!SetFilePointerEx(Recording->File, Start, nullptr, FILE_BEGIN) ||
           !Win32WriteRecordingHeader(Recording->File, Recording->FrameCount))
        {
            OutputDebugStringA("Could not finalize input recording.\n");
        }
        CloseHandle(Recording->File);
        Recording->File = INVALID_HANDLE_VALUE;
        Recording->IsRecording = false;
    }
}

internal bool32
Win32RewindPlayback(win32_input_recording *Recording, game_memory *Memory)
{
    if(!SetFilePointerEx(Recording->File, Recording->FirstInputOffset, nullptr, FILE_BEGIN))
    {
        return false;
    }

    *(game_state *)Memory->PermanentStorage = Recording->InitialState;
    Recording->FrameCount = Recording->TotalTicks;
    return true;
}

internal bool32
Win32ReadRecordingHeader(HANDLE File, const game_memory *Memory,
                         win32_input_recording *Recording)
{
    win32_recording_prefix Prefix = {};
    if(!Win32ReadFileData(File, &Prefix, sizeof(Prefix)) ||
       Prefix.Magic != WIN32_INPUT_RECORDING_MAGIC) return false;

    uint64 FirstInputOffset;
    uint32 TickCount;
    uint32 StateSize = (uint32)sizeof(game_state);
    uint32 InputSize = (uint32)sizeof(game_input);
    if(Prefix.Version >= 3 && Prefix.Version <= WIN32_INPUT_RECORDING_VERSION)
    {
        if(Prefix.Version == 3)
        {
            StateSize = (uint32)offsetof(game_state, Node);
            InputSize = (uint32)offsetof(game_input, Maneuver);
        }
        else if(Prefix.Version < 7)
            StateSize = (uint32)offsetof(game_state, SimulationSeconds);
        else if(Prefix.Version == 7)
            StateSize = (uint32)offsetof(game_state, LegCount);
        else if(Prefix.Version == 8)
            StateSize = (uint32)offsetof(game_state, Roll);
        win32_recording_v3_fields Header = {};
        if(!Win32ReadFileData(File, &Header, sizeof(Header)) ||
           Header.StateSize != StateSize || Header.InputSize != InputSize) return false;

        FirstInputOffset = sizeof(Prefix) + sizeof(Header) + StateSize;
        TickCount = Header.FrameCount;
    }
    else if(Prefix.Version == 2)
    {
        win32_recording_v2_fields Legacy = {};
        if(!Win32ReadFileData(File, &Legacy, sizeof(Legacy)) ||
           sizeof(game_state) != 16 || Legacy.InputSize != sizeof(game_input) ||
           Legacy.PermanentStorageSize != Memory->PermanentStorageSize ||
           Legacy.TransientStorageSize != Memory->TransientStorageSize) return false;

        FirstInputOffset = sizeof(Prefix) + sizeof(Legacy) +
                           Legacy.PermanentStorageSize + Legacy.TransientStorageSize;
        TickCount = Legacy.FrameCount;
    }
    else return false;

    LARGE_INTEGER FileSize = {};
    if(!TickCount || !GetFileSizeEx(File, &FileSize) ||
       (uint64)FileSize.QuadPart != FirstInputOffset + (uint64)TickCount * InputSize)
        return false;

    Recording->Version = Prefix.Version;
    Recording->StateSize = StateSize;
    Recording->InputSize = InputSize;
    Recording->FirstInputOffset.QuadPart = (LONGLONG)FirstInputOffset;
    Recording->TotalTicks = TickCount;
    return true;
}

internal bool32
Win32BeginPlaybackInput(win32_input_recording *Recording, game_memory *Memory)
{
    if(!Memory->IsInitialized || !Memory->PermanentStorage ||
       Memory->PermanentStorageSize < sizeof(game_state)) return false;
    bool32 Result = false;
    HANDLE File = CreateFileA("handmade_input_0.hhr", GENERIC_READ, FILE_SHARE_READ,
                              0, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, 0);
    if(File != INVALID_HANDLE_VALUE)
    {
        Recording->InitialState = {};
        if(Win32ReadRecordingHeader(File, Memory, Recording) &&
           Win32ReadFileData(File, &Recording->InitialState, Recording->StateSize))
        {
            // Earlier snapshots only followed Earth and had padding at BodyIndex.
            if(Recording->Version < 6)
                Recording->InitialState.Camera.BodyIndex = 0;
            Recording->InitialState.LegacyStaticMap = Recording->Version < 7;
            if(Recording->Version == 4)
                Recording->InitialState.Node.DeltaVMode = delta_v_mode::Manual;
            Recording->File = File;
            Result = Win32RewindPlayback(Recording, Memory);
            Recording->IsPlaying = Result;
        }

        if(!Result)
        {
            CloseHandle(File);
            Recording->File = INVALID_HANDLE_VALUE;
        }
    }

    return(Result);
}

internal void
Win32EndPlaybackInput(win32_input_recording *Recording)
{
    if(Recording->IsPlaying)
    {
        CloseHandle(Recording->File);
        Recording->File = INVALID_HANDLE_VALUE;
        Recording->IsPlaying = false;
    }
}

// note: XInputGetState
#define X_INPUT_GET_STATE(name) DWORD name(DWORD dwUserIndex, XINPUT_STATE *pState)
typedef X_INPUT_GET_STATE(x_input_get_state);

X_INPUT_GET_STATE(XInputGetStateStub)
{
    return(ERROR_DEVICE_NOT_CONNECTED);
}
global_variable x_input_get_state *XInputGetState_ = XInputGetStateStub;
#define XInputGetState XInputGetState_

// note: XInputSetState
#define X_INPUT_SET_STATE(name) DWORD name(DWORD dwUserIndex, XINPUT_VIBRATION *pVibration)
typedef X_INPUT_SET_STATE(x_input_set_state);

X_INPUT_SET_STATE(XInputSetStateStub)
{
    return(ERROR_DEVICE_NOT_CONNECTED);
}
global_variable x_input_set_state *XInputSetState_ = XInputSetStateStub;
#define XInputSetState XInputSetState_

#if HANDMADE_INTERNAL
internal debug_read_file_result DEBUGPlatformReadEntireFile(const char *Filename);
internal void DEBUGPlatformFreeFileMemory(void *Memory);
internal bool32 DEBUGPlatformWriteEntireFile(const char *Filename, uint32 MemorySize, void *Memory);

internal debug_read_file_result
DEBUGPlatformReadEntireFile(const char *Filename)
{
    debug_read_file_result Result = {};

    HANDLE FileHandle =  CreateFileA(Filename, GENERIC_READ, FILE_SHARE_READ, 0, OPEN_EXISTING, 0, 0);
    if(FileHandle != INVALID_HANDLE_VALUE)
    {
        LARGE_INTEGER FileSize;
        if(GetFileSizeEx(FileHandle, &FileSize))
        {
            // todo: Defines for maximum values
            uint32 FileSize32 = SafeTruncateUInt64(FileSize.QuadPart);
            Result.Contents = VirtualAlloc(0,FileSize32, MEM_RESERVE|MEM_COMMIT, PAGE_READWRITE);
            if(Result.Contents)
            {
                DWORD BytesToRead;
                if(ReadFile(FileHandle, Result.Contents, FileSize32, &BytesToRead, 0) && 
                   (FileSize32 == BytesToRead)) // note: BytesToRead is [out] 
                {
                    // note: file reads sueecessfully!
                    Result.ContentsSize = FileSize32;
                }
                else
                {
                    DEBUGPlatformFreeFileMemory(Result.Contents);
                    Result.Contents = 0;
                }
            }
            else
            {
                // todo: Logging
            }
        }
        else
        {
            // todo: Logging
        }
    
        CloseHandle(FileHandle);

    }
    else
    {
        // todo: Logging
    }

    return(Result);
}

internal void
DEBUGPlatformFreeFileMemory(void *Memory)
{
    if(Memory)
    {
        VirtualFree(Memory, 0, MEM_RELEASE);
    }
}


internal bool32
DEBUGPlatformWriteEntireFile(const char *Filename, uint32 MemorySize, void *Memory)
{
    bool32 Result = false;

    HANDLE FileHandle =  CreateFileA(Filename, GENERIC_WRITE, 0, 0, CREATE_ALWAYS, 0, 0);
    if(FileHandle != INVALID_HANDLE_VALUE)
    {
        DWORD BytesWritten;
        if(WriteFile(FileHandle, Memory, MemorySize, &BytesWritten, 0))
        {
            // note: file writes sueecessfully!
            Result = (BytesWritten == MemorySize);
        }
        else
        {
            // todo: Logging
            
        }

        CloseHandle(FileHandle);
    }
    else
    {
        // todo: Logging
        
    }
        
    return(Result);
}
#endif // HANDMADE_INTERNAL

internal void
Win32LoadXInput(void)
{
    HMODULE XInputLibrary = LoadLibraryA("xinput1_4.dll");
    if(XInputLibrary)
    {
        XInputGetState = (x_input_get_state *)GetProcAddress(XInputLibrary, "XInputGetState");
        XInputSetState = (x_input_set_state *)GetProcAddress(XInputLibrary, "XInputSetState");
    }
}

win32_window_dimension
Win32GetWindowDimension(HWND Window)
{
    win32_window_dimension Result;
  
    RECT ClientRect;
    GetClientRect(Window, &ClientRect);
    Result.Width = ClientRect.right - ClientRect.left;
    Result.Height = ClientRect.bottom - ClientRect.top;
  
    return(Result);
}

internal void
Win32ResizeDIBSection(win32_off_screen_buffer &Buffer,
                      int Width, int Height)
{
    if(Buffer.Memory)
    {
        VirtualFree(Buffer.Memory, 0, MEM_RELEASE);
    }
    Buffer.Width = Width;
    Buffer.Height = Height;
    Buffer.BytesPerPixel = 4;
  
    Buffer.Info.bmiHeader.biSize = sizeof(Buffer.Info.bmiHeader);
    Buffer.Info.bmiHeader.biWidth = Buffer.Width;
    Buffer.Info.bmiHeader.biHeight = -Buffer.Height; // refresh top-down
    Buffer.Info.bmiHeader.biPlanes = 1;
    // note: something called unaligned penalty
    // 8 for red 8 for green 8 for blue 8 for padding
    Buffer.Info.bmiHeader.biBitCount =32;
    Buffer.Info.bmiHeader.biCompression = BI_RGB;

    int BitmapMemorySize = (Buffer.Width*Buffer.Height)*Buffer.BytesPerPixel;
    Buffer.Memory = VirtualAlloc(0, BitmapMemorySize, MEM_RESERVE|MEM_COMMIT, PAGE_READWRITE);
    Buffer.Pitch = Buffer.Width*Buffer.BytesPerPixel;
}


internal void
Win32DisplayBufferInWindow(win32_off_screen_buffer *Buffer,
                           HDC DeviceContext,
                           int WindowWidth, int WindowHeight)
{
    if(WindowWidth <= 0 || WindowHeight <= 0 || !Buffer->Memory) return;

    // Preserve bright one-pixel strokes on the dark background when shrinking.
    // The default AND mode can erase them. Use direct pixel copies at 1:1 or larger.
    bool Shrinking = WindowWidth < Buffer->Width || WindowHeight < Buffer->Height;
    SetStretchBltMode(DeviceContext, Shrinking ? WHITEONBLACK : COLORONCOLOR);
    StretchDIBits(DeviceContext,
                  0, 0, WindowWidth, WindowHeight,
                  0, 0, Buffer->Width, Buffer->Height,
                  Buffer->Memory,
                  &Buffer->Info,
                  DIB_RGB_COLORS, SRCCOPY);
}

internal void
Win32PresentFrame(HWND Window, HDC DC, win32_d3d11 &D, D3D_DRIVER_TYPE Driver)
{
    if(GlobalToggleDisplay)
    {
        GlobalToggleDisplay = false;
        GlobalUseD3D = !GlobalUseD3D;
        if(!GlobalUseD3D) Win32ShutdownD3D11(D);
    }
    win32_window_dimension Size = Win32GetWindowDimension(Window);
    if(Size.Width <= 0 || Size.Height <= 0 || IsIconic(Window)) return;
    if(GlobalUseD3D)
    {
        HRESULT Hr = D.Device ? Win32CreateTarget(D, Size.Width, Size.Height) :
            Win32InitializeD3D11(D, Window, GlobalBackbuffer, Size.Width, Size.Height, Driver);
        if(SUCCEEDED(Hr))
        {
            Win32DrawFrame(D, GlobalBackbuffer);
            // The existing 120 Hz frame limiter owns pacing, independent of monitor refresh.
            Hr = D.Swap->Present(0, 0);
        }
        if(SUCCEEDED(Hr)) return;
        char Error[160];
        sprintf_s(Error, "D3D11 failed (0x%08lX), using GDI. Press F5 to retry.\n", (unsigned long)Hr);
        OutputDebugStringA(Error);
        Win32ShutdownD3D11(D);
        GlobalUseD3D = false;
    }
    Win32DisplayBufferInWindow(&GlobalBackbuffer, DC, Size.Width, Size.Height);
}

LRESULT CALLBACK
Win32MainWindowCallback(HWND Window,
			UINT Message,
			WPARAM WParam,
			LPARAM LParam)
{
    LRESULT Result = 0;
    switch(Message)
    {
        case WM_SIZE:
        {
        } break;
        case WM_DESTROY:
        {
            GlobalRunning = false;
        } break;
        case WM_CLOSE:
        {
            GlobalRunning = false;
        } break;
        case WM_ACTIVATEAPP:
        {
            OutputDebugStringA("WM_ACTIVATEAPP\n");
        } break;
        case WM_KILLFOCUS:
        case WM_CANCELMODE:
        {
            // A matching key-up may go to the next window instead.
            if(Message == WM_KILLFOCUS) GlobalKeyboardResetRequested = true;
            if(GetCapture() == Window) ReleaseCapture();
            Result = DefWindowProcA(Window, Message, WParam, LParam);
        } break;
        case WM_SYSKEYDOWN:
        case WM_SYSKEYUP:
        case WM_KEYDOWN:
        case WM_KEYUP:
        {
            Assert(!"Keyboard input came in through a non-dispatch message!!!")

                } break;
        case WM_PAINT:
        {
            PAINTSTRUCT Paint;
            HDC DeviceContext = BeginPaint(Window, &Paint);
            // BeginPaint clips to the dirty region. Keep the full frame's mapping.
            if(!GlobalUseD3D)
            {
                win32_window_dimension Dimension = Win32GetWindowDimension(Window);
                Win32DisplayBufferInWindow(&GlobalBackbuffer, DeviceContext, Dimension.Width, Dimension.Height);
            }
            EndPaint(Window, &Paint);
        } break;		
        default:
        {
            Result = DefWindowProcA(Window, Message, WParam, LParam);
        } break;
    }
    return(Result);
}

internal void
Win32ProcessKeyboardMessage(game_button_state *NewState, bool32 IsDown)
{
    // Ignore duplicates, including a late key-up after a focus reset.
    if(NewState->EndedDown == IsDown) return;
    NewState->EndedDown = IsDown;
    ++NewState->HalfTransitionCount;
}


internal real32
Win32ProcessXInputStickValue(SHORT Value, SHORT DeadZoneThreshold)
{
    real32 Result = 0;
    if(Value < -DeadZoneThreshold)
    {
        Result = (Value + DeadZoneThreshold) / (32768.0f - DeadZoneThreshold);
    }
    else if(Value > DeadZoneThreshold)
    {
        Result = (Value - DeadZoneThreshold) / (32767.0f - DeadZoneThreshold);
    }

    return(Result);
}


internal void
Win32ProcessXInputDigitalButton(DWORD XInputButtonState,
                                game_button_state *OldState, DWORD ButtonBit,
                                game_button_state *NewState)
{
    NewState->EndedDown = ((XInputButtonState & ButtonBit) == ButtonBit);
    NewState->HalfTransitionCount += (OldState->EndedDown != NewState->EndedDown) ? 1 : 0;
}

internal void
Win32ProcessPendingMessages(HWND Window, game_input *Input, win32_game_code *Game, game_memory *Memory)
{
    local_persist POINTS LastDragPosition;
    local_persist int WheelRemainder;
    auto HUD = [&](hud_event Event, int A=0, int B=0) {
        return GlobalCockpit && Game->HUDInput && Memory->IsInitialized &&
               Game->HUDInput(Memory, Input, Event, A, B);
    };
    game_controller_input *KeyboardController = GetController(Input, 0);
    auto ReleaseArrows = [&]() {
        Input->RollLeft = Input->RollRight = 0;
        KeyboardController->MoveLeft = {};
        KeyboardController->MoveRight = {};
        KeyboardController->MoveUp = {};
    };
    MSG Message;
                    
    for(;;)
    {
        bool32 HasMessage = PeekMessage(&Message, 0, 0, 0, PM_REMOVE);
        // PeekMessage can dispatch WM_KILLFOCUS even when the queue is empty.
        if(GlobalKeyboardResetRequested)
        {
            GlobalKeyboardResetRequested = false;
#if HANDMADE_INTERNAL
            Input->Maneuver = {};
#endif
            Input->WarpKeys = 0;
            Input->RollLeft = Input->RollRight = Input->CircularReset = 0;
            for(auto &Button : KeyboardController->Buttons)
                Win32ProcessKeyboardMessage(&Button, false);
        }
        if(!HasMessage) break;

        switch(Message.message)
        {
            case WM_QUIT:
            {
                GlobalRunning = false;
            } break;
            case WM_MOUSEWHEEL:
            {
                int Delta = GET_WHEEL_DELTA_WPARAM(Message.wParam);
                if(GlobalCockpit)
                {
                    WheelRemainder += Delta;
                    int Steps = WheelRemainder/WHEEL_DELTA;
                    WheelRemainder %= WHEEL_DELTA;
                    for(int I=0; I<abs(Steps); ++I) HUD(Steps>0 ? hud_event::Up : hud_event::Down);
                }
                else Input->WheelSteps += (real32)Delta/WHEEL_DELTA;
            } break;
#if HANDMADE_INTERNAL
            case WM_RBUTTONDOWN:
            {
                if(GlobalCockpit) break;
                win32_window_dimension Size = Win32GetWindowDimension(Window);
                if(Message.hwnd == Window && Size.Width > 0 && Size.Height > 0)
                {
                    // Undo the same per-axis stretch used to display the backbuffer.
                    POINTS P = MAKEPOINTS(Message.lParam);
                    auto &Plan = Input->Maneuver;
                    Plan.Width = GlobalBackbuffer.Width;
                    Plan.Height = GlobalBackbuffer.Height;
                    Plan.Click = {P.x * (real64)Plan.Width / Size.Width,
                                  P.y * (real64)Plan.Height / Size.Height};
                    GlobalShowHUD = true;
                }
            } break;
#endif
            case WM_LBUTTONDOWN:
            case WM_MOUSEMOVE:
            case WM_LBUTTONUP:
            {
                if(GlobalCockpit)
                {
                    if(Message.hwnd==Window && Message.message==WM_LBUTTONDOWN)
                    {
                        POINTS P=MAKEPOINTS(Message.lParam);
                        auto Size=Win32GetWindowDimension(Window);
                        if(Size.Width>0 && Size.Height>0 &&
                           HUD(hud_event::Click,P.x*GameViewWidth/Size.Width,P.y*GameViewHeight/Size.Height))
                            ReleaseArrows();
                    }
                    break;
                }
                if(Message.hwnd != Window)
                {
                    DispatchMessageA(&Message);
                    break;
                }
                // Client coordinates may be negative while dragging outside the window.
                POINTS Cursor = MAKEPOINTS(Message.lParam);
                if(Message.message == WM_LBUTTONDOWN)
                {
                    LastDragPosition = Cursor;
                    SetCapture(Window);
                }
                else if(GetCapture() == Window)
                {
                    win32_window_dimension Size = Win32GetWindowDimension(Window);
                    if(Size.Width > 0 && Size.Height > 0 && GlobalBackbuffer.Height > 0)
                    {
                        // Both presenters stretch each axis independently to the client area.
                        real64 Aspect = (real64)GlobalBackbuffer.Width / GlobalBackbuffer.Height;
                        Input->MouseDrag.X += (Cursor.x - LastDragPosition.x) * Aspect / Size.Width;
                        Input->MouseDrag.Y += (real64)(Cursor.y - LastDragPosition.y) / Size.Height;
                    }
                    LastDragPosition = Cursor;
                    if(Message.message == WM_LBUTTONUP) ReleaseCapture();
                }
            } break;
            case WM_SYSKEYDOWN:
            case WM_SYSKEYUP:
            case WM_KEYDOWN:
            case WM_KEYUP:
            {
                                
                uint32 VKCode = (uint32)Message.wParam;
                bool32 WasDown = ((Message.lParam & (1 << 30)) != 0);
                bool32 IsDown = ((Message.lParam & (1u << 31)) == 0);
                if(Message.message == WM_KEYDOWN && !WasDown)
                {
                    if(VKCode == VK_OEM_3)
                    {
                        HUD(hud_event::Close);
                        WheelRemainder=0;
                        GlobalCockpit = !GlobalCockpit;
                        ReleaseArrows();
                        if(GetCapture() == Window) ReleaseCapture();
                        Input->MouseDrag = {};
                        Input->WheelSteps = 0;
                        break;
                    }
                    else if(GlobalCockpit && VKCode == VK_TAB)
                    {
                        ReleaseArrows();
                        HUD(hud_event::Focus);
                    }
                }
                if(GlobalCockpit && Message.message==WM_KEYDOWN && VKCode!=VK_TAB &&
                   VKCode!=VK_SHIFT && VKCode!=VK_CONTROL && VKCode!=VK_OEM_3 &&
                   !(VKCode>=VK_F1 && VKCode<=VK_F12))
                {
                    hud_event Event=hud_event::Other;
                    int Letter=0;
                    if(VKCode>='A' && VKCode<='Z') Letter='a'+(VKCode-'A');
                    if(VKCode>='0' && VKCode<='9') Letter=(int)VKCode;
                    if(VKCode==VK_SPACE) Letter=' ';
                    if(VKCode==VK_OEM_2) Letter='/';
                    if(Letter) Event=hud_event::Character;
                    if(VKCode==VK_RETURN) Event=hud_event::Enter;
                    if(VKCode==VK_ESCAPE) Event=hud_event::Escape;
                    if(VKCode==VK_BACK) Event=hud_event::Back;
                    if(VKCode==VK_UP) Event=hud_event::Up;
                    if(VKCode==VK_DOWN) Event=hud_event::Down;
                    if(WasDown && Event!=hud_event::Back && Event!=hud_event::Up && Event!=hud_event::Down)
                        Event=hud_event::Other;
                    if(HUD(Event,Letter,(GetKeyState(VK_SHIFT)&0x8000)!=0))
                    {
                        ReleaseArrows();
                        break;
                    }
                }
#if HANDMADE_INTERNAL
                // Allow keyboard repeat for adjustments, but toggle only on the first press.
                if(Message.message == WM_KEYDOWN)
                {
                    auto &Plan = Input->Maneuver;
                    bool Fine = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
                    bool Control = (GetKeyState(VK_CONTROL) & 0x8000) != 0;
                    int16 StepKm = Control ? (Fine ? 1 : 1000) : (Fine ? 10 : 100);
                    if(VKCode == VK_OEM_4) Plan.AltitudeStepKm -= StepKm;
                    if(VKCode == VK_OEM_6) Plan.AltitudeStepKm += StepKm;
                    if(VKCode == 'F' && !WasDown) Plan.ToggleFrame = ShowLocalSystem;
                    if(VKCode == 'Y' && !WasDown)
                    {
                        Plan.ToggleFrame = Fine ? AutoFrame : (GlobalCockpit ? CycleCockpitFrame : CycleMapFrame);
                    }
                    if(VKCode == 'T' && !WasDown)
                    {
                        Plan.TargetAction = Plan.TargetAction == CycleTarget ? 0 : CycleTarget;
                        GlobalShowHUD = true;
                    }
                    if(VKCode == 'P' && !WasDown)
                    {
                        Plan.TargetAction = Fine ? ClearPlan : AddToPlan;
                        GlobalShowHUD = true;
                    }
                    if((VKCode == 'M' || VKCode == 'U') && !WasDown)
                    {
                        uint8 Action = VKCode == 'U' ? ToggleHohmann : 1;
                        Plan.Toggle = Plan.Toggle == Action ? 0 : Action;
                        GlobalShowHUD = true;
                    }
                    if(VKCode == VK_RETURN && !WasDown)
                    {
                        Plan.Execute = !Plan.Execute;
                        GlobalShowHUD = true;
                    }
                    if(VKCode == 'J') Plan.MoveSeconds -= Fine ? 1 : 60;
                    if(VKCode == 'L') Plan.MoveSeconds += Fine ? 1 : 60;
                    if(VKCode == 'K') Plan.ChangeMS -= Fine ? 1 : 10;
                    if(VKCode == 'I') Plan.ChangeMS += Fine ? 1 : 10;
                }
#endif
                if(IsDown != WasDown)
                {
                    if(VKCode == VK_F1)
                    {
                        if(IsDown) GlobalRecordInputRequested = true;
                    }
                    else if(VKCode == VK_F2)
                    {
                        if(IsDown) GlobalPlaybackInputRequested = true;
                    }
                    else if(VKCode == VK_F5 && IsDown)
                    {
                        GlobalToggleDisplay = !GlobalToggleDisplay;
                    }
#if HANDMADE_INTERNAL
                    else if(VKCode == VK_F3)
                    {
                        if(IsDown) GlobalShowGrid = !GlobalShowGrid;
                    }
                    else if(VKCode == VK_F4 && IsDown && !(Message.lParam & (1u << 29)))
                    {
                        GlobalShowHUD = !GlobalShowHUD;
                    }
#endif
                    else if(VKCode >= '1' && VKCode <= '3')
                    {
                        uint8 Bit = (uint8)(1u << (VKCode - '1'));
                        if(IsDown) Input->WarpKeys |= Bit;
                        else Input->WarpKeys &= ~Bit;
                    }
                    else if(VKCode == 'W')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->ActionUp, IsDown);
                    }
                    else if(VKCode == 'A')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->ActionLeft, IsDown);
                    }
                    else if(VKCode == 'S')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->ActionDown, IsDown);
                    }
                    else if(VKCode == 'D')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->ActionRight, IsDown);
                    }
                    else if(VKCode == 'Q')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->LeftShoulder, IsDown);
                    }
                    else if(VKCode == 'E')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->RightShoulder, IsDown);
                    }
                    else if(VKCode == 'Z')
                    {
                        if(IsDown) Input->CircularReset = (GetKeyState(VK_SHIFT)&0x8000)!=0;
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveDown, IsDown);
                    }
                    else if(GlobalCockpit && VKCode == VK_LEFT)
                    {
                        Input->RollLeft = (uint8)IsDown;
                    }
                    else if(GlobalCockpit && VKCode == VK_RIGHT)
                    {
                        Input->RollRight = (uint8)IsDown;
                    }
                    else if(VKCode == VK_UP)
                    {
                        Win32ProcessKeyboardMessage(GlobalCockpit ? &KeyboardController->MoveRight :
                                                    &KeyboardController->MoveUp, IsDown);
                    }
                    else if(VKCode == VK_LEFT)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveLeft, IsDown);
                    }
                    else if(GlobalCockpit && VKCode == VK_DOWN)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveLeft, IsDown);
                    }
                    else if(VKCode == VK_RIGHT)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveRight, IsDown);
                    }
                    else if(VKCode == VK_ESCAPE)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->Start, IsDown);
                    }
                    else if(VKCode == VK_SPACE)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->Back, IsDown);
                    }
                }

                bool32 AltKeyWasDown = (Message.lParam & (1 << 29));
                if((VKCode == VK_F4) && AltKeyWasDown) 
                {
                    GlobalRunning = false;
                }
            } break;
                            
            default:
            {
                TranslateMessage(&Message);
                DispatchMessageA(&Message);
            } break;
        }
    }
}

internal LARGE_INTEGER
Win32GetWallClock(void)
{
    LARGE_INTEGER Result;
    QueryPerformanceCounter(&Result);

    return(Result);
}

internal real64
Win32GetSecondsElapsed(LARGE_INTEGER Start,
                       LARGE_INTEGER End)
{
    int64 CounterElapsed =
        End.QuadPart - Start.QuadPart;

    real64 Result =
        (real64)CounterElapsed /
        (real64)GlobalPerfCountFrequency;

    return(Result);
}


internal LARGE_INTEGER
Win32WaitForFrameEnd(LARGE_INTEGER FrameStart, real64 TargetSecondsPerFrame)
{
    // Sleep(25); // for testing
    LARGE_INTEGER Now = Win32GetWallClock();
    real64 Remaining = TargetSecondsPerFrame - Win32GetSecondsElapsed(FrameStart, Now);
    if(Remaining > 0.0)
    {
        // Leave a margin for the scheduler. Sleep takes whole milliseconds.
        DWORD WholeMS = (DWORD)(Remaining * 1000.0);
        if(WholeMS > 1)
        {
            Sleep(WholeMS - 1);
        }

        // Recheck the actual time after Sleep, even if it overslept.
        Now = Win32GetWallClock();
        while(Win32GetSecondsElapsed(FrameStart, Now) < TargetSecondsPerFrame)
        {
            YieldProcessor();
            Now = Win32GetWallClock();
        }
    }
    return(Now);
}

// Each recording entry represents one simulation tick, independent of rendering.
internal uint32
Win32RunUpdates(win32_game_code *Game, game_memory *Memory, game_input *Input,
                win32_input_recording *Recording, real64 FrameTime, real64 *Accumulator)
{
    constexpr real64 GameUpdateHz = 120;
    constexpr real64 FixedDeltaTime = 1.0 / GameUpdateHz;
    constexpr real64 MaxFrameTime = 0.250;

    if(!Game->IsValid || !Memory->IsInitialized) return 0;

    // Clamp only new time. Keep the fractional remainder from the previous frame.
    *Accumulator += (FrameTime < MaxFrameTime) ? FrameTime : MaxFrameTime;
    uint32 Count = 0;
    // Repeated subtraction can leave a full tick a fraction of a picosecond short.
    constexpr real64 RoundingTolerance = 1.0e-12;
    while(*Accumulator + RoundingTolerance >= FixedDeltaTime)
    {
        game_input TickInput = *Input;
        if(Recording->IsPlaying)
        {
            TickInput = {}; // V3 has no planner commands. Ignore live controls during playback.
            // Rewind on the next tick so the last update can still be rendered.
            if((!Recording->FrameCount && !Win32RewindPlayback(Recording, Memory)) ||
               !Win32ReadFileData(Recording->File, &TickInput, Recording->InputSize))
            {
                Win32EndPlaybackInput(Recording);
                OutputDebugStringA("Input playback ended unexpectedly.\n");
                TickInput = *Input;
            }
            else
            {
                // Reproduce the viewport used when the player clicked a maneuver node.
                TickInput.Maneuver.PlaybackVersion = (uint8)Recording->Version;
                if(Recording->Version < 9)
                    TickInput.RollLeft = TickInput.RollRight = TickInput.CircularReset = 0;
                if(Recording->Version == 4) TickInput.Maneuver.LegacyDeltaV = true;
            }
        }
        else if(Recording->IsRecording)
        {
            if(Win32WriteFileData(Recording->File, &TickInput, (uint32)sizeof(TickInput)))
            {
                ++Recording->FrameCount;
            }
            else
            {
                Win32EndRecordingInput(Recording);
                OutputDebugStringA("Input recording stopped after a file write error.\n");
            }
        }

        Game->Update(Memory, &TickInput, (real32)FixedDeltaTime);
        *Accumulator -= FixedDeltaTime;
        if(*Accumulator < 0.0) *Accumulator = 0.0;
        ++Count;

        // Held buttons apply to every tick, transitions only to the first.
        if(Count == 1)
        {
            Input->Maneuver = {};
            Input->WheelSteps = 0.0f;
            Input->CircularReset = 0;
            Input->MouseDrag = {};
            for(auto &Controller : Input->Controllers)
                for(auto &Button : Controller.Buttons)
                    Button.HalfTransitionCount = 0;
        }

        if(Recording->IsPlaying)
        {
            --Recording->FrameCount;
        }
    }
    return Count;
}

int CALLBACK
WinMain(
    HINSTANCE Instance,
    HINSTANCE PrevInstance,
    LPSTR CommandLine,
    int ShowCode)
{
    LARGE_INTEGER PerfCountFrequencyResult;
    QueryPerformanceFrequency(&PerfCountFrequencyResult);
    GlobalPerfCountFrequency = PerfCountFrequencyResult.QuadPart;

    Assert(GlobalPerfCountFrequency > 0);

    Win32LoadXInput();

    WNDCLASSA WindowClass = {};

    Win32ResizeDIBSection(GlobalBackbuffer, GameViewWidth, GameViewHeight);
    if(!GlobalBackbuffer.Memory) return 1;
    GlobalUseD3D = lstrcmpiA(CommandLine, "-gdi") != 0;
    D3D_DRIVER_TYPE Driver = lstrcmpiA(CommandLine, "-warp") == 0 ?
                            D3D_DRIVER_TYPE_WARP : D3D_DRIVER_TYPE_HARDWARE;
    bool CheckDisplay = false;
    int ExitCode = 0;
#if HANDMADE_INTERNAL
    if(lstrcmpiA(CommandLine, "-check-warp") == 0) Driver = D3D_DRIVER_TYPE_WARP;
    CheckDisplay = !lstrcmpiA(CommandLine, "-check-warp") || !lstrcmpiA(CommandLine, "-check-d3d11");
    if(CheckDisplay) ExitCode = 2;
#endif

    WindowClass.style = CS_HREDRAW|CS_VREDRAW|CS_OWNDC;
    WindowClass.lpfnWndProc = Win32MainWindowCallback;
    WindowClass.hInstance = Instance;
    WindowClass.lpszClassName = "HandmadeHeroWindowClass";
	
    if (RegisterClassA(&WindowClass))
    {
        // Start at 1:1 pixels when possible. Only shrink the window, never the backbuffer.
        DWORD WindowStyle = WS_OVERLAPPEDWINDOW;
        if(!CheckDisplay) WindowStyle |= WS_VISIBLE;
        int X = CW_USEDEFAULT, Y = CW_USEDEFAULT;
        int Width = CW_USEDEFAULT, Height = CW_USEDEFAULT;
        RECT Work = {}, Frame = {};
        if(SystemParametersInfoA(SPI_GETWORKAREA, 0, &Work, 0) &&
           AdjustWindowRect(&Frame, WindowStyle, FALSE))
        {
            int FrameWidth = Frame.right - Frame.left;
            int FrameHeight = Frame.bottom - Frame.top;
            int WorkWidth = Work.right - Work.left;
            int WorkHeight = Work.bottom - Work.top;
            real64 Scale = fmin(1.0, fmin((real64)(WorkWidth - FrameWidth) / GlobalBackbuffer.Width,
                                         (real64)(WorkHeight - FrameHeight) / GlobalBackbuffer.Height));
            if(Scale > 0)
            {
                Width = FrameWidth + (int)round(Scale * GlobalBackbuffer.Width);
                Height = FrameHeight + (int)round(Scale * GlobalBackbuffer.Height);
                X = Work.left + (WorkWidth - Width) / 2;
                Y = Work.top + (WorkHeight - Height) / 2;
            }
        }
        HWND Window = 
            CreateWindowExA(
                0,
                WindowClass.lpszClassName,
                "Handmade Hero",
                WindowStyle,
                X, Y, Width, Height,
                0,
                0,
                Instance,
                0);
        if (Window)
        { 
            // note: already specified CS_OWNDC
            // to ensure every window get its own DC,
            // no need to share with others. 
            HDC DeviceContext = GetDC(Window);          

            GlobalRunning = true;

#if HANDMADE_INTERNAL
            LPVOID BaseAddress = (LPVOID)Terabytes(2);
#else
            LPVOID BaseAddress = 0;
#endif
            
            game_memory GameMemory = {};
            GameMemory.PermanentStorageSize = Megabytes(64);
            GameMemory.TransientStorageSize = Gigabytes(1);

            uint64 TotalSize = GameMemory.PermanentStorageSize + GameMemory.TransientStorageSize;
            GameMemory.PermanentStorage = VirtualAlloc(BaseAddress, (size_t)TotalSize,
                                                       MEM_RESERVE|MEM_COMMIT, PAGE_READWRITE);
            GameMemory.TransientStorage = ((uint8 *)GameMemory.PermanentStorage +
                                           GameMemory.PermanentStorageSize);
#if HANDMADE_INTERNAL
            GameMemory.DEBUGPlatformReadEntireFile = DEBUGPlatformReadEntireFile;
            GameMemory.DEBUGPlatformFreeFileMemory = DEBUGPlatformFreeFileMemory;
            GameMemory.DEBUGPlatformWriteEntireFile = DEBUGPlatformWriteEntireFile;
#endif
            
            if(GameMemory.PermanentStorage && GameMemory.TransientStorage)
            {
                win32_game_code GameCode = {};
                char GameDLLPath[MAX_PATH];
                Win32GetExeRelativePath(GameDLLPath, (DWORD)ArrayCount(GameDLLPath), "handmade.dll");
                Win32LoadGameCode(&GameCode, "handmade.dll", "handmade_temp.dll");

                game_input Input[2] = {};
                game_input *NewInput = &Input[0];
                game_input *OldInput = &Input[1];
                win32_input_recording InputRecording = {};
                InputRecording.File = INVALID_HANDLE_VALUE;

                constexpr bool EnableAudio = false;
                bool AudioReady = false;
                if constexpr(EnableAudio)
                {
                    AudioReady = SUCCEEDED(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED));
                    if(!AudioReady) OutputDebugStringA("COM unavailable, audio disabled.\n");
                }
                win32_audio Audio = {};
                ULONGLONG AudioRetryAt = 0;

                constexpr real64 TargetRenderHz = 120;
                constexpr real64 TargetSecondsPerFrame = 1.0 / TargetRenderHz;
                real64 Accumulator = 0.0;
                real64 FrameTime = 0.0;
                real64 StatsTime = 0.0;
                real64 RenderSeconds = 0, SubmitSeconds = 0;
                win32_d3d11 Display = {};
                uint32 RenderCount = 0;
                uint32 UpdateCount = 0;
                constexpr UINT TimerPeriodMS = 1;
                bool32 TimerPeriodSet = (timeBeginPeriod(TimerPeriodMS) == TIMERR_NOERROR);
                LARGE_INTEGER LastCounter = Win32GetWallClock();

                uint64 LastCycleCount = __rdtsc();
                
                while(GlobalRunning)
                {
                    FILETIME NewDLLWriteTime = Win32GetLastWriteTime(GameDLLPath);
                    if(!GameCode.IsValid ||
                       CompareFileTime(&NewDLLWriteTime, &GameCode.DLLLastWriteTime) > 0)
                    {
                        Win32LoadGameCode(&GameCode, "handmade.dll", "handmade_temp.dll");
                    }
                    if(GameCode.IsValid && !GameMemory.IsInitialized)
                    {
                        GameCode.Initialize(&GameMemory);
                    }

                    game_controller_input *OldkeyboardController = GetController(OldInput, 0);
                    game_controller_input *NewKeyboardController = GetController(NewInput, 0);
                    *NewKeyboardController = {};
                    NewKeyboardController->IsConnected = true;
                    
                    for(int ButtonIndex = 0;
                        ButtonIndex < ArrayCount(NewKeyboardController->Buttons);
                        ++ButtonIndex)
                    {
                        NewKeyboardController->Buttons[ButtonIndex].EndedDown =
                            OldkeyboardController->Buttons[ButtonIndex].EndedDown;
                    }
                    
                    NewInput->WheelSteps = OldInput->WheelSteps;
                    NewInput->WarpKeys = OldInput->WarpKeys;
                    NewInput->RollLeft = OldInput->RollLeft;
                    NewInput->RollRight = OldInput->RollRight;
                    NewInput->CircularReset = OldInput->CircularReset;
                    NewInput->MouseDrag = OldInput->MouseDrag;
                    NewInput->Maneuver = OldInput->Maneuver;
                    Win32ProcessPendingMessages(Window, NewInput, &GameCode, &GameMemory);
             
                    // todo: need to not poll disconnected controllers
                    // to avoid xinput frame hit on older libraries
                    // todo: should we poll this more frequently?
                    DWORD MaxControllerCount = XUSER_MAX_COUNT; // XUSER_MAX_COUNT = 4
                    if(MaxControllerCount > (ArrayCount(NewInput->Controllers) - 1))
                    {
                        MaxControllerCount = (ArrayCount(NewInput->Controllers) - 1);
                    }
                
                    for (DWORD ControllerIndex = 0;
                         ControllerIndex < MaxControllerCount;
                         ++ControllerIndex)
                    {
                        // note: make Controllers[0] avaiable for keyboard
                        DWORD OurControllerIndex = ControllerIndex + 1; 

                        game_controller_input *OldController = GetController(OldInput, OurControllerIndex);
                        game_controller_input *NewController = GetController(NewInput, OurControllerIndex);
                        *NewController = {};
                        
                        XINPUT_STATE ControllerState;
                        if(XInputGetState(ControllerIndex, &ControllerState) == ERROR_SUCCESS)
                        {
                            NewController->IsConnected = true;
                                
                            // note: this controller is plugged in
                            XINPUT_GAMEPAD *Pad = &ControllerState.Gamepad;

                            NewController->StickAverageX = Win32ProcessXInputStickValue(
                                Pad->sThumbLX, XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE);
                            NewController->StickAverageY = Win32ProcessXInputStickValue(
                                Pad->sThumbLY, XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE);

                            if(NewController->StickAverageX != 0.0f || NewController->StickAverageY != 0.0f)
                            {
                                NewController->IsAnalog = true;
                            }
                            
                            // Keep D-pad buttons independent of the analog camera axes.
                            Win32ProcessXInputDigitalButton(Pad->wButtons, &OldController->MoveLeft,
                                                            XINPUT_GAMEPAD_DPAD_LEFT, &NewController->MoveLeft);
                            Win32ProcessXInputDigitalButton(Pad->wButtons, &OldController->MoveRight,
                                                            XINPUT_GAMEPAD_DPAD_RIGHT, &NewController->MoveRight);
                            Win32ProcessXInputDigitalButton(Pad->wButtons, &OldController->MoveDown,
                                                            XINPUT_GAMEPAD_DPAD_DOWN, &NewController->MoveDown);
                            Win32ProcessXInputDigitalButton(Pad->wButtons, &OldController->MoveUp,
                                                            XINPUT_GAMEPAD_DPAD_UP, &NewController->MoveUp);

                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->ActionDown,
                                                            XINPUT_GAMEPAD_A,
                                                            &NewController->ActionDown);
                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->ActionRight,
                                                            XINPUT_GAMEPAD_B,
                                                            &NewController->ActionRight);
                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->ActionLeft,
                                                            XINPUT_GAMEPAD_X,
                                                            &NewController->ActionLeft);
                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->ActionUp,
                                                            XINPUT_GAMEPAD_Y,
                                                            &NewController->ActionUp);
                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->LeftShoulder,
                                                            XINPUT_GAMEPAD_LEFT_SHOULDER,
                                                            &NewController->LeftShoulder);
                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->RightShoulder,
                                                            XINPUT_GAMEPAD_RIGHT_SHOULDER,
                                                            &NewController->RightShoulder);

                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->Start,
                                                            XINPUT_GAMEPAD_START,
                                                            &NewController->Start);

                            Win32ProcessXInputDigitalButton(Pad->wButtons,
                                                            &OldController->Back,
                                                            XINPUT_GAMEPAD_BACK,
                                                            &NewController->Back);                        
                        }
                        else
                        {
                            // note: the controller is not available
                            NewController->IsConnected = false;
                            
                        }
                    }

                    if(GlobalRecordInputRequested)
                    {
                        GlobalRecordInputRequested = false;
                        if(InputRecording.IsPlaying)
                        {
                            Win32EndPlaybackInput(&InputRecording);
                        }
                        if(InputRecording.IsRecording)
                        {
                            Win32EndRecordingInput(&InputRecording);
                            OutputDebugStringA("Input recording stopped.\n");
                        }
                        else if(Win32BeginRecordingInput(&InputRecording, &GameMemory))
                        {
                            OutputDebugStringA("Input recording started. Press F1 to stop.\n");
                        }
                        else
                        {
                            OutputDebugStringA("Could not start input recording.\n");
                        }
                    }
                    else if(GlobalPlaybackInputRequested)
                    {
                        GlobalPlaybackInputRequested = false;
                        if(InputRecording.IsRecording)
                        {
                            Win32EndRecordingInput(&InputRecording);
                        }
                        if(InputRecording.IsPlaying)
                        {
                            Win32EndPlaybackInput(&InputRecording);
                            OutputDebugStringA("Input playback stopped.\n");
                        }
                        else if(Win32BeginPlaybackInput(&InputRecording, &GameMemory))
                        {
                            OutputDebugStringA("Looping input playback. Press F2 to stop.\n");
                        }
                        else
                        {
                            OutputDebugStringA("Could not load input recording.\n");
                        }
                    }

                    // Carry unconsumed transitions across frames with no simulation tick.
                    for(int C = 0; C < ArrayCount(NewInput->Controllers); ++C)
                    {
                        game_controller_input *Controller = GetController(NewInput, C);
                        for(int B = 0; B < ArrayCount(Controller->Buttons); ++B)
                        {
                            Controller->Buttons[B].HalfTransitionCount +=
                                OldInput->Controllers[C].Buttons[B].HalfTransitionCount;
                        }
                    }

                    UpdateCount += Win32RunUpdates(&GameCode, &GameMemory, NewInput,
                                                   &InputRecording, FrameTime, &Accumulator);
                    game_offscreen_buffer Buffer = {};
                    Buffer.Memory = GlobalBackbuffer.Memory;
                    Buffer.Width = GlobalBackbuffer.Width;
                    Buffer.Height = GlobalBackbuffer.Height;
                    Buffer.Pitch = GlobalBackbuffer.Pitch;
                    Buffer.CockpitPage = GlobalCockpit ? 1 : 0;
#if HANDMADE_INTERNAL
                    Buffer.DebugShowGrid = GlobalShowGrid;
                    Buffer.DebugShowHUD = GlobalShowHUD;
#endif
                    LARGE_INTEGER RenderStart = Win32GetWallClock();
                    GameCode.Render(&GameMemory, &Buffer);
                    RenderSeconds += Win32GetSecondsElapsed(RenderStart, Win32GetWallClock());
#if HANDMADE_INTERNAL
                    if(CheckDisplay)
                    {
                        if(!GameCode.IsValid) break;
                        HRESULT Hr = Win32InitializeD3D11(Display, Window, GlobalBackbuffer,
                                                        Buffer.Width, Buffer.Height, Driver);
                        if(SUCCEEDED(Hr)) Hr = Win32CheckFrame(Display, GlobalBackbuffer, 1);
                        if(SUCCEEDED(Hr)) Hr = Win32CheckFrame(Display, GlobalBackbuffer, 2);
                        if(SUCCEEDED(Hr)) Hr = Win32CheckFrame(Display, GlobalBackbuffer, 1);
                        // Exercise the actual Win32 routing, including switching
                        // views mid-turn and typing Z in the terminal.
                        game_input Probe = {};
                        auto &KeysDown = Probe.Controllers[0];
                        auto Key = [&](int VK, bool Down = true) {
                            PostMessageA(Window, Down ? WM_KEYDOWN : WM_KEYUP, VK, Down ? 1 : 0xC0000001);
                            Win32ProcessPendingMessages(Window, &Probe, &GameCode, &GameMemory);
                        };
                        Key('Y'); Key('Y',false);
                        if(Probe.Maneuver.ToggleFrame!=CycleMapFrame) Hr=E_FAIL;
                        Key(VK_LEFT);
                        Key(VK_UP);
                        if(!KeysDown.MoveLeft.EndedDown || !KeysDown.MoveUp.EndedDown || Probe.RollLeft) Hr=E_FAIL;
                        Key(VK_OEM_3); Key(VK_OEM_3,false);
                        if(KeysDown.MoveLeft.EndedDown || KeysDown.MoveUp.EndedDown) Hr=E_FAIL;
                        Key('Y'); Key('Y',false);
                        if(Probe.Maneuver.ToggleFrame!=CycleCockpitFrame) Hr=E_FAIL;
                        Key(VK_LEFT,false); Key(VK_UP,false);
                        Key(VK_RIGHT); Key(VK_DOWN);
                        if(!Probe.RollRight || !KeysDown.MoveLeft.EndedDown || KeysDown.MoveDown.EndedDown) Hr=E_FAIL;
                        Key(VK_RIGHT,false); Key(VK_DOWN,false);
                        Key(VK_LEFT); Key(VK_UP);
                        if(!Probe.RollLeft || !KeysDown.MoveRight.EndedDown || KeysDown.MoveUp.EndedDown) Hr=E_FAIL;
                        Key(VK_TAB); Key(VK_TAB,false);
                        Key('Z'); Key('Z',false);
                        if(Probe.RollLeft || KeysDown.MoveRight.EndedDown || KeysDown.MoveDown.HalfTransitionCount) Hr=E_FAIL;
                        Key(VK_OEM_3); Key(VK_OEM_3,false);
                        Key(VK_LEFT,false); Key(VK_UP,false);
                        Key('Z'); Key('Z',false);
                        if(GlobalCockpit || KeysDown.MoveDown.HalfTransitionCount!=2) Hr=E_FAIL;
                        // Open plan, choose Direct, scroll to Earth and its Moon,
                        // then confirm. No key should leak through to flight input.
                        constexpr int Wheel=-1;
                        const int Keys[] = {VK_OEM_3,'P','L','A','N',VK_RETURN,VK_RETURN,
                                            Wheel,Wheel,VK_RETURN,Wheel,VK_RETURN,VK_RETURN,VK_OEM_3};
                        for(int I = 0; SUCCEEDED(Hr) && I < ArrayCount(Keys); ++I)
                        {
                            if(Keys[I]==Wheel) PostMessageA(Window, WM_MOUSEWHEEL, MAKEWPARAM(0,-WHEEL_DELTA), 0);
                            else
                            {
                                PostMessageA(Window, WM_KEYDOWN, Keys[I], 1);
                                PostMessageA(Window, WM_KEYDOWN, Keys[I], 0x40000001);
                                PostMessageA(Window, WM_KEYUP, Keys[I], 0xC0000001);
                            }
                            Win32ProcessPendingMessages(Window, NewInput, &GameCode, &GameMemory);
                            Buffer.CockpitPage = GlobalCockpit ? 1 : 0;
                            bool Saved=I>=ArrayCount(Keys)-2;
                            if(GlobalCockpit!=(I!=ArrayCount(Keys)-1) ||
                               NewInput->Maneuver.TargetAction!=(Saved?SetItinerary:0) ||
                               (Saved && NewInput->Maneuver.Itinerary.Stops[0]!=1) ||
                               NewInput->Maneuver.MoveSeconds || NewInput->Maneuver.Execute ||
                               NewInput->WheelSteps || GetController(NewInput,0)->ActionLeft.HalfTransitionCount)
                            {
                                Hr=E_FAIL;
                                break;
                            }
                            GameCode.Render(&GameMemory, &Buffer);
                            Hr = Win32CheckFrame(Display, GlobalBackbuffer, 1);
                        }
                        ExitCode = FAILED(Hr) ? (int)Hr : 0;
                        break;
                    }
#endif
                    ++RenderCount;

                    if(AudioReady)
                    {
                        Win32ServiceAudio(&Audio, &AudioRetryAt, &GameMemory, GameCode.GetSoundSamples);
                    }

                    LARGE_INTEGER SubmitStart = Win32GetWallClock();
                    Win32PresentFrame(Window, DeviceContext, Display, Driver);
                    SubmitSeconds += Win32GetSecondsElapsed(SubmitStart, Win32GetWallClock());

                    // Include display time in the budget and waiting in the frame statistics.
                    LARGE_INTEGER EndCounter =
                        Win32WaitForFrameEnd(LastCounter, TargetSecondsPerFrame);
                    FrameTime = Win32GetSecondsElapsed(LastCounter, EndCounter);
                    LastCounter = EndCounter;

                    // Measure real wall time, including waits and long stalls.
                    StatsTime += FrameTime;
                    if(StatsTime >= 1.0)
                    {
                        uint64 EndCycleCount = __rdtsc();
                        real64 MCPF = (real64)(EndCycleCount - LastCycleCount) /
                                      (1000000.0 * RenderCount);
                        char DebugBuffer[256];
                        sprintf_s(DebugBuffer, sizeof(DebugBuffer),
                                  "%.2f FPS | %.2f UPS | %.3f ms/f | %.2f MCPF | remainder %.3f ms\n",
                                  RenderCount / StatsTime, UpdateCount / StatsTime,
                                  StatsTime * 1000.0 / RenderCount, MCPF, Accumulator * 1000.0);
                        OutputDebugStringA(DebugBuffer);
                        const char *Backend = !GlobalUseD3D ? "GDI" :
                            (Driver == D3D_DRIVER_TYPE_WARP ? "D3D11 WARP" : "D3D11 HW");
                        sprintf_s(DebugBuffer, "Handmade Hero | %s | %.1f FPS | CPU draw %.2f ms | submit %.2f ms",
                                  Backend, RenderCount / StatsTime, RenderSeconds * 1000 / RenderCount,
                                  SubmitSeconds * 1000 / RenderCount);
                        SetWindowTextA(Window, DebugBuffer);
                        RenderSeconds = SubmitSeconds = 0;
                        LastCycleCount = EndCycleCount;
                        StatsTime = 0.0;
                        RenderCount = 0;
                        UpdateCount = 0;
                    }

                    game_input *Temp = NewInput;
                    NewInput = OldInput;
                    OldInput = Temp;
                }

                if(TimerPeriodSet)
                {
                    timeEndPeriod(TimerPeriodMS);
                }
                Win32ShutdownD3D11(Display);
                Win32EndRecordingInput(&InputRecording);
                Win32EndPlaybackInput(&InputRecording);
                Win32CloseAudio(&Audio);
                if(AudioReady) CoUninitialize();
                Win32UnloadGameCode(&GameCode);
            }
            else
            {
                // todo: Logging
                
            }
        }
        else
        {
            // todo: Logging
                
        }
    }
    else
    {
        // todo: Logging
            
    }
    VirtualFree(GlobalBackbuffer.Memory, 0, MEM_RELEASE);
    return ExitCode;
}
