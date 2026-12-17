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
#include <dsound.h>
#include <stdio.h>

#include "handmade.h"
#include "win32_handmade.h"
// todo: Implement sine ourselves


// todo: this is a global varible for now
global_variable bool32 GlobalRunning;
global_variable win32_off_screen_buffer GlobalBackbuffer;
global_variable LPDIRECTSOUNDBUFFER GlobalSecondaryBuffer;
global_variable bool32 GlobalRecordInputRequested;
global_variable bool32 GlobalPlaybackInputRequested;
global_variable int64 GlobalPerfCountFrequency;

struct win32_game_code
{
    HMODULE DLL;
    game_update_and_render *UpdateAndRender;
    FILETIME DLLLastWriteTime;
    bool32 IsValid;
};

internal GAME_UPDATE_AND_RENDER(GameUpdateAndRenderStub)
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
        FreeLibrary(GameCode->DLL);
        GameCode->DLL = 0;
    }
    GameCode->IsValid = false;
    GameCode->UpdateAndRender = GameUpdateAndRenderStub;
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
                game_update_and_render *UpdateAndRender =
                    (game_update_and_render *)GetProcAddress(DLL, "GameUpdateAndRender");
                if(UpdateAndRender)
                {
                    GameCode->DLL = DLL;
                    GameCode->UpdateAndRender = UpdateAndRender;
                    GameCode->DLLLastWriteTime = NewDLLWriteTime;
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

struct win32_input_recording_header
{
    uint32 Magic;
    uint32 Version;
    uint64 PermanentStorageSize;
    uint64 TransientStorageSize;
    uint32 InputSize;
    uint32 FrameCount;
};

struct win32_input_recording
{
    HANDLE File;
    uint32 FrameCount;
    uint64 PermanentStorageSize;
    uint64 TransientStorageSize;
    bool32 IsRecording;
    bool32 IsPlaying;
};

#define WIN32_INPUT_RECORDING_MAGIC 0x48485231 // "HHR1"
#define WIN32_INPUT_RECORDING_VERSION 1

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
Win32WriteMemory(HANDLE File, void *Memory, uint64 Size)
{
    bool32 Result = true;
    uint8 *At = (uint8 *)Memory;
    while(Size && Result)
    {
        DWORD ChunkSize = (Size > Megabytes(1)) ? (DWORD)Megabytes(1) : (DWORD)Size;
        DWORD BytesWritten = 0;
        Result = WriteFile(File, At, ChunkSize, &BytesWritten, 0) && (BytesWritten == ChunkSize);
        At += BytesWritten;
        Size -= BytesWritten;
    }
    return(Result);
}

internal bool32
Win32ReadMemory(HANDLE File, void *Memory, uint64 Size)
{
    bool32 Result = true;
    uint8 *At = (uint8 *)Memory;
    while(Size && Result)
    {
        DWORD ChunkSize = (Size > Megabytes(1)) ? (DWORD)Megabytes(1) : (DWORD)Size;
        DWORD BytesRead = 0;
        Result = ReadFile(File, At, ChunkSize, &BytesRead, 0) && (BytesRead == ChunkSize);
        At += BytesRead;
        Size -= BytesRead;
    }
    return(Result);
}

internal bool32
Win32BeginRecordingInput(win32_input_recording *Recording, game_memory *Memory)
{
    bool32 Result = false;
    const char *Filename = "handmade_input_0.hhr";
    HANDLE File = CreateFileA(Filename, GENERIC_READ|GENERIC_WRITE, 0, 0,
                              CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, 0);
    if(File != INVALID_HANDLE_VALUE)
    {
        win32_input_recording_header Header = {};
        Header.Magic = WIN32_INPUT_RECORDING_MAGIC;
        Header.Version = WIN32_INPUT_RECORDING_VERSION;
        Header.PermanentStorageSize = Memory->PermanentStorageSize;
        Header.TransientStorageSize = Memory->TransientStorageSize;
        Header.InputSize = (uint32)sizeof(game_input);

        uint64 TotalMemorySize = Header.PermanentStorageSize + Header.TransientStorageSize;
        if(Win32WriteFileData(File, &Header, (uint32)sizeof(Header)) &&
           Win32WriteMemory(File, Memory->PermanentStorage, TotalMemorySize))
        {
            Recording->File = File;
            Recording->FrameCount = 0;
            Recording->PermanentStorageSize = Memory->PermanentStorageSize;
            Recording->TransientStorageSize = Memory->TransientStorageSize;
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
        win32_input_recording_header Header = {};
        Header.Magic = WIN32_INPUT_RECORDING_MAGIC;
        Header.Version = WIN32_INPUT_RECORDING_VERSION;
        Header.PermanentStorageSize = Recording->PermanentStorageSize;
        Header.TransientStorageSize = Recording->TransientStorageSize;
        Header.InputSize = (uint32)sizeof(game_input);
        Header.FrameCount = Recording->FrameCount;

        LARGE_INTEGER Start = {};
        if(SetFilePointerEx(Recording->File, Start, 0, FILE_BEGIN))
        {
            Win32WriteFileData(Recording->File, &Header, (uint32)sizeof(Header));
        }
        CloseHandle(Recording->File);
        Recording->File = INVALID_HANDLE_VALUE;
        Recording->IsRecording = false;
    }
}

internal bool32
Win32BeginPlaybackInput(win32_input_recording *Recording, game_memory *Memory)
{
    bool32 Result = false;
    HANDLE File = CreateFileA("handmade_input_0.hhr", GENERIC_READ, FILE_SHARE_READ,
                              0, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, 0);
    if(File != INVALID_HANDLE_VALUE)
    {
        win32_input_recording_header Header = {};
        uint64 TotalMemorySize = Memory->PermanentStorageSize + Memory->TransientStorageSize;
        LARGE_INTEGER FileSize = {};
        if(GetFileSizeEx(File, &FileSize) &&
           Win32ReadFileData(File, &Header, (uint32)sizeof(Header)) &&
           Header.Magic == WIN32_INPUT_RECORDING_MAGIC &&
           Header.Version == WIN32_INPUT_RECORDING_VERSION &&
           Header.PermanentStorageSize == Memory->PermanentStorageSize &&
           Header.TransientStorageSize == Memory->TransientStorageSize &&
           Header.InputSize == sizeof(game_input) && Header.FrameCount &&
           (uint64)FileSize.QuadPart == sizeof(Header) + TotalMemorySize +
                                      ((uint64)Header.FrameCount * sizeof(game_input)) &&
           Win32ReadMemory(File, Memory->PermanentStorage, TotalMemorySize))
        {
            // Reject truncated snapshots/frames by checking the exact expected file size above.
            Recording->File = File;
            Recording->FrameCount = Header.FrameCount;
            Recording->IsPlaying = true;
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

#define DIRECT_SOUND_CREATE(name) HRESULT WINAPI name(LPCGUID pcGuidDevice, LPDIRECTSOUND *ppDS, LPUNKNOWN pUnkOuter)
typedef DIRECT_SOUND_CREATE(direct_sound_create);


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

internal void
win32InitDSound(HWND Window, int32 SamplesPerSecond, int32 BufferSize)
{
    // note: Load the library
    HMODULE DSoundLibrary = LoadLibraryA("dsound.dll");
    if(DSoundLibrary)
    {
        // note: Get a DirectSound object!
        direct_sound_create *DirectSoundCreate = (direct_sound_create *)
            GetProcAddress(DSoundLibrary, "DirectSoundCreate");

        LPDIRECTSOUND DirectSound;
      
        if(DirectSoundCreate && SUCCEEDED(DirectSoundCreate(0, &DirectSound, 0)))
        {
            WAVEFORMATEX WaveFormat = {};
            WaveFormat.wFormatTag = WAVE_FORMAT_PCM;
            WaveFormat.nChannels = 2;
            WaveFormat.nSamplesPerSec = SamplesPerSecond;
            WaveFormat.wBitsPerSample = 16;
            WaveFormat.nBlockAlign =(WaveFormat.nChannels*WaveFormat.wBitsPerSample) / 8;
            WaveFormat.nAvgBytesPerSec= WaveFormat.nSamplesPerSec*WaveFormat.nBlockAlign;
            WaveFormat.cbSize = 0;

            if(SUCCEEDED(DirectSound->SetCooperativeLevel(Window, DSSCL_PRIORITY)))
            {
                DSBUFFERDESC BufferDescription = {};
                BufferDescription.dwSize = sizeof(BufferDescription);
                BufferDescription.dwFlags = DSBCAPS_PRIMARYBUFFER;

                // note: "Create" a primary buffer
                // todo: 
                LPDIRECTSOUNDBUFFER PrimaryBuffer;
                if(SUCCEEDED(DirectSound->CreateSoundBuffer(&BufferDescription, &PrimaryBuffer, 0)))
                {
                    
                    
                    if(SUCCEEDED(PrimaryBuffer->SetFormat(&WaveFormat)))
                    {
                        // note: we have finally set the format!
                    }
                    else
                    {
                        // todo: Diagnostic
                    }
                }
                else
                {
                    // todo: Diagnostic
                }
            }
            else
            {
                // todo: Diagnostic
            }
          
            DSBUFFERDESC BufferDescription = {};
            BufferDescription.dwSize = sizeof(BufferDescription);
            BufferDescription.dwFlags = 0;
            BufferDescription.dwBufferBytes = BufferSize;
            BufferDescription.lpwfxFormat = &WaveFormat;
            LPDIRECTSOUNDBUFFER SecondaryBuffer;
            
            if(SUCCEEDED(DirectSound->CreateSoundBuffer(&BufferDescription, &SecondaryBuffer, 0)))
            {
                GlobalSecondaryBuffer = SecondaryBuffer;
            }
        }
        else
        {
            // todo: Diagnostic
        }
    }
    else
    {
        // todo: Diagnostic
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
                           int WindowWidth, int WindowHeight
    )
{
    StretchDIBits(DeviceContext,
                  /*
                    X, Y, Width, Height,
                    X, Y, Width, Height,
                  */
                  0, 0, WindowWidth, WindowHeight,
                  0, 0, Buffer->Width, Buffer->Height,
                  Buffer->Memory,
                  &Buffer->Info,
                  DIB_RGB_COLORS, SRCCOPY);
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
            int Width = Paint.rcPaint.right - Paint.rcPaint.left;
            int Height = Paint.rcPaint.bottom - Paint.rcPaint.top;

            win32_window_dimension Dimension = Win32GetWindowDimension(Window);

            Win32DisplayBufferInWindow(&GlobalBackbuffer,
                                       DeviceContext,
                                       Width, Height);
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
Win32ClearBuffer(win32_sound_output *SoundOutput)
{
    VOID *Region1;
    DWORD Region1Size;
    VOID *Region2;
    DWORD Region2Size;

    if(SUCCEEDED(GlobalSecondaryBuffer->Lock(0, SoundOutput->SecondaryBufferSize,
                                             &Region1, &Region1Size,
                                             &Region2, &Region2Size,
                                             0)))
    {

        // todo: assert that Region1Size/Region2Size is valid
        int8 *DestSample = (int8 *)Region1;
        for(DWORD ByteIndex = 0;
            ByteIndex < Region1Size;
            ++ByteIndex)
        {
            *DestSample++ = 0;
        }

        DestSample = (int8 *)Region2;
        for(DWORD ByteIndex = 0;
            ByteIndex < Region2Size;
            ++ByteIndex)
        {
            *DestSample++ = 0;
        }
        GlobalSecondaryBuffer->Unlock(Region1, Region1Size, Region2, Region2Size);
    }
}

internal void
Win32FillSoundBuffer(win32_sound_output *SoundOutput, DWORD ByteToLock, DWORD BytesToWrite,
                     game_sound_output_buffer *SourceBuffer)
{
    
    VOID *Region1;
    DWORD Region1Size;
    VOID *Region2;
    DWORD Region2Size;

    if(SUCCEEDED(GlobalSecondaryBuffer->Lock(ByteToLock, BytesToWrite,
                                             &Region1, &Region1Size,
                                             &Region2, &Region2Size,
                                             0)))
    {

        // todo: assert that Region1Size/Region2Size is valid
        DWORD Region1SampleCount = Region1Size/SoundOutput->BytesPerSample;
        int16 *DestSample = (int16 *)Region1;
        int16 *SourceSample = SourceBuffer->Samples;
        for(DWORD SampleIndex = 0;
            SampleIndex < Region1SampleCount;
            ++SampleIndex)
        {
            *DestSample++ = *SourceSample++;
            *DestSample++ = *SourceSample++;
            ++SoundOutput->RunningSampleIndex;
        }

        DWORD Region2SampleCount = Region2Size/SoundOutput->BytesPerSample;
        DestSample = (int16 *)Region2;
        for(DWORD SampleIndex = 0;
            SampleIndex < Region2SampleCount;
            ++SampleIndex)
        {
            *DestSample++ = *SourceSample++;
            *DestSample++ = *SourceSample++;
            ++SoundOutput->RunningSampleIndex;
        }
                        
        GlobalSecondaryBuffer->Unlock(Region1, Region1Size, Region2, Region2Size);
    }
}

internal void
Win32ProcessKeyboardMessage(game_button_state *NewState, bool32 IsDown)
{
    Assert(NewState->EndedDown != IsDown);

    NewState->EndedDown = IsDown;
    ++NewState->HalfTransitionCount;
}


internal real32
Win32ProcessXInputStickValue(SHORT Value, SHORT DeadZoneThreshold)
{
    real32 Result = 0;
    if(Value < -DeadZoneThreshold)
    {
        Result = (real32)((Value - DeadZoneThreshold) / (32768.0f - DeadZoneThreshold));
    }
    else if(Value > DeadZoneThreshold)
    {
        Result = (real32)((Value - DeadZoneThreshold) / (32768.0f - DeadZoneThreshold));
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
Win32ProcessPendingMessages(game_controller_input *KeyboardController)
{
    MSG Message;
                    
    while(PeekMessage(&Message, 0, 0, 0, PM_REMOVE))
    {
        switch(Message.message)
        {
            case WM_QUIT:
            {
                GlobalRunning = false;
            }
            case WM_SYSKEYDOWN:
            case WM_SYSKEYUP:
            case WM_KEYDOWN:
            case WM_KEYUP:
            {
                                
                uint32 VKCode = (uint32)Message.wParam;
                bool32 WasDown = ((Message.lParam & (1 << 30)) != 0);
                bool32 IsDown = ((Message.lParam & (1 << 31)) == 0);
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
                    else if(VKCode == 'W')
                    {
                    }
                    else if(VKCode == 'A')
                    {
                    }
                    else if(VKCode == 'S')
                    {
                    }
                    else if(VKCode == 'D')
                    {
                    }
                    else if(VKCode == 'Q')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->LeftShoulder, IsDown);
                    }
                    else if(VKCode == 'E')
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->RightShoulder, IsDown);
                    }
                    else if(VKCode == VK_UP)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveUp, IsDown);
                    }
                    else if(VKCode == VK_LEFT)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveLeft, IsDown);
                    }
                    else if(VKCode == VK_DOWN)
                    {
                        Win32ProcessKeyboardMessage(&KeyboardController->MoveDown, IsDown);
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

    Win32ResizeDIBSection(GlobalBackbuffer, 1280,720);

    WindowClass.style = CS_HREDRAW|CS_VREDRAW|CS_OWNDC;
    WindowClass.lpfnWndProc = Win32MainWindowCallback;
    WindowClass.hInstance = Instance;
    WindowClass.lpszClassName = "HandmadeHeroWindowClass";
	
    if (RegisterClassA(&WindowClass))
    {
        HWND Window = 
            CreateWindowExA(
                0,
                WindowClass.lpszClassName,
                "Handmade Hero",
                WS_OVERLAPPEDWINDOW|WS_VISIBLE,
                CW_USEDEFAULT,
                CW_USEDEFAULT,
                CW_USEDEFAULT,
                CW_USEDEFAULT,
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

            // Sound test
            win32_sound_output SoundOutput = {};

            SoundOutput.SamplesPerSecond = 48000;
            SoundOutput.RunningSampleIndex = 0;
            SoundOutput.BytesPerSample = sizeof(int16)*2;
            SoundOutput.SecondaryBufferSize = SoundOutput.SamplesPerSecond*SoundOutput.BytesPerSample;
            SoundOutput.LatencySampleCount = SoundOutput.SamplesPerSecond / 15;
            win32InitDSound(Window, SoundOutput.SamplesPerSecond, SoundOutput.SecondaryBufferSize);
            Win32ClearBuffer(&SoundOutput);
            GlobalSecondaryBuffer->Play(0, 0, DSBPLAY_LOOPING);

            GlobalRunning = true;
            int16 *Samples = (int16 *)VirtualAlloc(0, SoundOutput.SecondaryBufferSize,
                                                   MEM_RESERVE|MEM_COMMIT, PAGE_READWRITE);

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
            
            if(Samples && GameMemory.PermanentStorage && GameMemory.TransientStorage)
            {
                win32_game_code GameCode = {};
                GameCode.UpdateAndRender = GameUpdateAndRenderStub;
                char GameDLLPath[MAX_PATH];
                Win32GetExeRelativePath(GameDLLPath, (DWORD)ArrayCount(GameDLLPath), "handmade.dll");
                Win32LoadGameCode(&GameCode, "handmade.dll", "handmade_temp.dll");

                game_input Input[2] = {};
                game_input *NewInput = &Input[0];
                game_input *OldInput = &Input[1];
                win32_input_recording InputRecording = {};
                InputRecording.File = INVALID_HANDLE_VALUE;

                constexpr real64 TargetSecondsPerFrame = 1.0 / 60.0;
                constexpr UINT TimerPeriodMS = 1;
                bool32 TimerPeriodSet = (timeBeginPeriod(TimerPeriodMS) == TIMERR_NOERROR);
                LARGE_INTEGER LastCounter = Win32GetWallClock();

                int64 LastCycleCount =  __rdtsc();
                
                while(GlobalRunning)
                {
                    FILETIME NewDLLWriteTime = Win32GetLastWriteTime(GameDLLPath);
                    if(!GameCode.IsValid ||
                       CompareFileTime(&NewDLLWriteTime, &GameCode.DLLLastWriteTime) > 0)
                    {
                        Win32LoadGameCode(&GameCode, "handmade.dll", "handmade_temp.dll");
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
                    
                    Win32ProcessPendingMessages(NewKeyboardController);
             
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
                            
                            // note: positive value is up,right, negetive is down, left
                            if(Pad->wButtons & XINPUT_GAMEPAD_DPAD_UP)
                            {
                                NewController->StickAverageY = 1.0f;
                                NewController->IsAnalog = false;
                            }
                            if(Pad->wButtons & XINPUT_GAMEPAD_DPAD_DOWN)
                            {
                                NewController->StickAverageY = -1.0f;
                                NewController->IsAnalog = false;
                            }
                            if(Pad->wButtons & XINPUT_GAMEPAD_DPAD_LEFT)
                            {
                                NewController->StickAverageX = -1.0f;
                                NewController->IsAnalog = false;
                            }
                            if(Pad->wButtons & XINPUT_GAMEPAD_DPAD_RIGHT)
                            {
                                NewController->StickAverageX = 1.0f;
                                NewController->IsAnalog = false;
                            }
                            
                            real32 Threshold = 0.5f;
                            Win32ProcessXInputDigitalButton(
                                (NewController->StickAverageX < -Threshold) ? 1 : 0,
                                &OldController->MoveLeft, 1,
                                &NewController->MoveLeft);

                            Win32ProcessXInputDigitalButton(
                                (NewController->StickAverageX > Threshold) ? 1 : 0,
                                &OldController->MoveRight, 1,
                                &NewController->MoveRight);

                            Win32ProcessXInputDigitalButton
                                (
                                    (NewController->StickAverageY < -Threshold) ? 1 : 0,
                                    &OldController->MoveDown, 1,
                                    &NewController->MoveDown);

                            Win32ProcessXInputDigitalButton(
                                (NewController->StickAverageY > Threshold) ? 1 : 0,
                                &OldController->MoveUp, 1,
                                &NewController->MoveUp);

                            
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
                            OutputDebugStringA("Input recording saved.\n");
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
                            OutputDebugStringA("Input playback started. Press F2 to stop.\n");
                        }
                        else
                        {
                            OutputDebugStringA("Could not load input recording.\n");
                        }
                    }

                    if(InputRecording.IsPlaying)
                    {
                        if(!Win32ReadFileData(InputRecording.File, NewInput,
                                              (uint32)sizeof(*NewInput)))
                        {
                            Win32EndPlaybackInput(&InputRecording);
                            OutputDebugStringA("Input playback ended unexpectedly.\n");
                        }
                    }
                    // important: set to 0 to avoid warnings,
                    // dont know cessy's initialization
                    DWORD ByteToLock = 0;
                    DWORD BytesToWrite = 0;

                    DWORD TargetCursor;
                    DWORD PlayCursor;
                    DWORD WriteCursor;
                    bool32 SoundIsValid = false;
                    if(SUCCEEDED(GlobalSecondaryBuffer->GetCurrentPosition(&PlayCursor, &WriteCursor)))
                    {
                        ByteToLock =((SoundOutput.RunningSampleIndex*SoundOutput.BytesPerSample) %
                                     SoundOutput.SecondaryBufferSize);
                    
                        TargetCursor =((PlayCursor +
                                        (SoundOutput.LatencySampleCount*SoundOutput.BytesPerSample)) %
                                       SoundOutput.SecondaryBufferSize);

                        if(ByteToLock > TargetCursor)
                        {
                            BytesToWrite = (SoundOutput.SecondaryBufferSize - ByteToLock);
                            BytesToWrite += TargetCursor;
                        }
                        else
                        {
                            BytesToWrite = TargetCursor - ByteToLock;
                        }
                        SoundIsValid =true;
                    }

                    game_sound_output_buffer SoundBuffer = {};
                    SoundBuffer.SamplesPerSecond = SoundOutput.SamplesPerSecond;
                    SoundBuffer.SampleCount = BytesToWrite / SoundOutput.BytesPerSample;
                    SoundBuffer.Samples = Samples;
                
                    game_offscreen_buffer Buffer = {};
                    Buffer.Memory = GlobalBackbuffer.Memory;
                    Buffer.Width = GlobalBackbuffer.Width;
                    Buffer.Height = GlobalBackbuffer.Height;
                    Buffer.Pitch = GlobalBackbuffer.Pitch;

                    if(InputRecording.IsRecording)
                    {
                        if(Win32WriteFileData(InputRecording.File, NewInput,
                                               (uint32)sizeof(*NewInput)))
                        {
                            ++InputRecording.FrameCount;
                        }
                        else
                        {
                            Win32EndRecordingInput(&InputRecording);
                            OutputDebugStringA("Input recording stopped after a file write error.\n");
                        }
                    }

                    GameCode.UpdateAndRender(&GameMemory, NewInput, &Buffer, &SoundBuffer);

                    if(InputRecording.IsPlaying)
                    {
                        if(InputRecording.FrameCount > 0)
                        {
                            --InputRecording.FrameCount;
                        }
                        if(InputRecording.FrameCount == 0)
                        {
                            Win32EndPlaybackInput(&InputRecording);
                            OutputDebugStringA("Input playback finished.\n");
                        }
                    }
                
                    // note: DirectSound output test
                    if(SoundIsValid)
                    {
                        Win32FillSoundBuffer(&SoundOutput, ByteToLock, BytesToWrite, &SoundBuffer);
                    }

                    win32_window_dimension Dimension = Win32GetWindowDimension(Window);
                    Win32DisplayBufferInWindow(&GlobalBackbuffer,
                                               DeviceContext,
                                               Dimension.Width, Dimension.Height);

                    // Include display time in the budget and waiting in the frame statistics.
                    LARGE_INTEGER EndCounter =
                        Win32WaitForFrameEnd(LastCounter, TargetSecondsPerFrame);
                    int64 EndCycleCount = __rdtsc();

                    // NOTE: Calculate elapsed time
                    real64 SecondsElapsed =
                        Win32GetSecondsElapsed(LastCounter, EndCounter);

                    // NOTE: Milliseconds per frame
                    real64 MSPerFrame = 1000.0 * SecondsElapsed;

                    // NOTE: Frames per second
                    real64 FPS =
                        (SecondsElapsed > 0.0) ?
                        (1.0 / SecondsElapsed) : 0.0;

                    // NOTE: Million TSC ticks per frame
                    int64 CyclesElapsed =
                        EndCycleCount - LastCycleCount;

                    real64 MCPF =
                        (real64)CyclesElapsed / 1000000.0;

#if 1
                    char DebugBuffer[256];

                    sprintf_s(DebugBuffer, sizeof(DebugBuffer),
                            "%.04f ms/f, %.02f FPS, %.02f MCPF\n",
                            MSPerFrame, FPS, MCPF);

                    OutputDebugStringA(DebugBuffer);
#endif

                    LastCounter = EndCounter;
                    LastCycleCount = EndCycleCount;

                    // todo: Should I clear these here?
                    game_input *Temp = NewInput;
                    NewInput = OldInput;
                    OldInput = Temp;
                }

                if(TimerPeriodSet)
                {
                    timeEndPeriod(TimerPeriodMS);
                }
                Win32EndRecordingInput(&InputRecording);
                Win32EndPlaybackInput(&InputRecording);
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
    return(0);
}
