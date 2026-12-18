#pragma once

#include <windows.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <stdio.h>

#include "handmade.h"

// Shared-mode WASAPI. All COM calls and game callbacks run on the main thread.
constexpr int Win32AudioRate = 48000;
struct win32_audio
{
    IAudioClient *Client;
    IAudioRenderClient *Render;
    UINT32 CapacityFrames;
    bool32 Started;
};

internal void
Win32CloseAudio(win32_audio *Audio)
{
    if(Audio->Started) Audio->Client->Stop();
    if(Audio->Render) Audio->Render->Release();
    if(Audio->Client) Audio->Client->Release();
    *Audio = {};
}

internal HRESULT
Win32OpenAudio(win32_audio *Audio)
{
    IMMDeviceEnumerator *Enumerator = nullptr;
    HRESULT HR = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL,
                                  IID_PPV_ARGS(&Enumerator));
    if(FAILED(HR)) return HR;

    IMMDevice *Device = nullptr;
    HR = Enumerator->GetDefaultAudioEndpoint(eRender, eConsole, &Device);
    Enumerator->Release();
    if(FAILED(HR)) return HR;

    HR = Device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr,
                          (void **)&Audio->Client);
    Device->Release();
    if(FAILED(HR)) return HR;

    // Keep the game format independent of the endpoint mix format.
    WAVEFORMATEX Format = {};
    Format.wFormatTag = WAVE_FORMAT_PCM;
    Format.nChannels = 2;
    Format.nSamplesPerSec = Win32AudioRate;
    Format.wBitsPerSample = 16;
    Format.nBlockAlign = 2 * sizeof(int16);
    Format.nAvgBytesPerSec = Format.nSamplesPerSec * Format.nBlockAlign;

    // REFERENCE_TIME is measured in 100 ns units. Request 60 ms at 60 FPS.
    constexpr REFERENCE_TIME BufferDuration = 60 * 10000;
    HR = Audio->Client->Initialize(AUDCLNT_SHAREMODE_SHARED,
                                   AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM,
                                   BufferDuration, 0, &Format, nullptr);
    if(FAILED(HR)) return HR;

    HR = Audio->Client->GetBufferSize(&Audio->CapacityFrames);
    if(FAILED(HR)) return HR;
    return Audio->Client->GetService(IID_PPV_ARGS(&Audio->Render));
}

internal HRESULT
Win32SubmitAudio(win32_audio *Audio, game_memory *Memory,
                 game_get_sound_samples *GetSoundSamples)
{
    UINT32 Padding = 0;
    HRESULT HR = Audio->Client->GetCurrentPadding(&Padding);
    if(FAILED(HR)) return HR;
    if(Padding > Audio->CapacityFrames) return E_UNEXPECTED;

    UINT32 Frames = Audio->CapacityFrames - Padding;
    if(!Frames) return S_OK;

    BYTE *Data = nullptr;
    HR = Audio->Render->GetBuffer(Frames, &Data);
    if(FAILED(HR)) return HR;

    // Only hold the borrowed buffer during synthesis. Never retain Data.
    DWORD Flags = AUDCLNT_BUFFERFLAGS_SILENT;
    if(GetSoundSamples && Memory->IsInitialized)
    {
        game_sound_output_buffer Buffer = {};
        Buffer.SamplesPerSecond = Win32AudioRate;
        Buffer.SampleCount = (int)Frames;
        Buffer.Samples = (int16 *)Data;
        GetSoundSamples(Memory, &Buffer);
        Flags = 0;
    }
    HR = Audio->Render->ReleaseBuffer(Frames, Flags);
    if(FAILED(HR)) return HR;

    // Prime the endpoint with the first packet before starting playback.
    if(!Audio->Started)
    {
        HR = Audio->Client->Start();
        if(SUCCEEDED(HR)) Audio->Started = true;
    }
    return HR;
}

// On failure, release partial initialization and retry the default endpoint later.
internal void
Win32ServiceAudio(win32_audio *Audio, ULONGLONG *RetryAt,
                  game_memory *Memory, game_get_sound_samples *GetSoundSamples)
{
    if(GetTickCount64() < *RetryAt) return;
    HRESULT HR = S_OK;
    if(!Audio->Client) HR = Win32OpenAudio(Audio);
    if(SUCCEEDED(HR)) HR = Win32SubmitAudio(Audio, Memory, GetSoundSamples);
    if(FAILED(HR))
    {
        char Message[128];
        sprintf_s(Message, "WASAPI error 0x%08lX. Retrying in 2 seconds.\n", (DWORD)HR);
        OutputDebugStringA(Message);
        Win32CloseAudio(Audio);
        *RetryAt = GetTickCount64() + 2000;
    }
}
