#include "handmade.h"

internal void
GameOutputSound(game_sound_output_buffer *SoundBuffer, int ToneHz)
{
    local_persist real32 tSine;
    int16 ToneVolume = 3000;
    int WavePeriod = SoundBuffer->SamplesPerSecond/ToneHz;

    int16 *SampleOut = SoundBuffer->Samples;
    for(int SampleIndex = 0;
        SampleIndex < SoundBuffer->SampleCount;
        ++SampleIndex)
    {
        real32 SineValue = sinf(tSine);
        int16 SampleValue = (int16)(SineValue * ToneVolume);

        *SampleOut++ = SampleValue;
        *SampleOut++ = SampleValue;

        tSine += 2.0f * Pi32 * 1.0f / (real32)WavePeriod;
    }
}

internal void
RenderWeirdGradient(game_offscreen_buffer *Buffer,
                    int BlueOffset, int GreenOffset)
{
    uint8 *Row = (uint8 *)Buffer->Memory;
    for(int Y = 0;Y < Buffer->Height;++Y)
    {
        uint32 *Pixel = (uint32 *)Row;
        for(int X = 0;X < Buffer->Width;++X)
        {
            /*
              Pixel in memory: BB GG RR xx
              0x xxRRGGBB
            */

            uint8 Blue = (uint8)(X + BlueOffset);
            uint8 Green =(uint8)(Y + GreenOffset);
            //uint8 Red = (uint8)(X + Y);
            uint8 Red = (uint8)(200);

            *Pixel++ = ((Red << 16)|(Green << 8) | Blue);
        }

        Row += Buffer->Pitch;
    }
}

extern "C" __declspec(dllexport)
GAME_UPDATE_AND_RENDER(GameUpdateAndRender)
{
    Assert((&Input->Controllers[0].Terminator - &Input->Controllers[0].Buttons[0]) == (ArrayCount(Input->Controllers[0].Buttons)));
    Assert(sizeof(game_state) <= Memory->PermanentStorageSize);

    game_state *GameState = (game_state *)Memory->PermanentStorage;
    if(!Memory->IsInitialized)
    {
#if HANDMADE_INTERNAL
        const char *Filename = __FILE__;

        debug_read_file_result File = Memory->DEBUGPlatformReadEntireFile(Filename);
        if(File.Contents)
        {
            Memory->DEBUGPlatformWriteEntireFile("test.out", // root D:/GameDevLearning/handmadehero/data
                                                 File.ContentsSize, File.Contents);

            Memory->DEBUGPlatformFreeFileMemory(File.Contents);
        }
#endif

        GameState->ToneHz = 256;

        // todo: This is may be more appropriate to do in platform layer
        Memory->IsInitialized = true;
    }

    for(int ControllerIndex = 0;
        ControllerIndex < ArrayCount(Input->Controllers);
        ++ControllerIndex)
    {
        game_controller_input *Controller = GetController(Input, ControllerIndex);
        if(Controller->IsAnalog)
        {
            // note: using analog movement tuning
            GameState->BlueOffset += (int)(4.0f*(Controller->StickAverageX));
            GameState->ToneHz = 256 + (int)(128.0f*(Controller->StickAverageY));
        }
        else
        {
            // note: using digital movement tuning
            if(Controller->MoveLeft.EndedDown)
            {
                GameState->BlueOffset -= 1;
            }

            if(Controller->MoveRight.EndedDown)
            {
                GameState->BlueOffset += 1;
            }

            if(Controller->MoveUp.EndedDown)
            {
                GameState->ToneHz += 1;
            }

            if(Controller->MoveDown.EndedDown)
            {
                GameState->ToneHz -= 1;

                if(GameState->ToneHz < 1)
                {
                    GameState->ToneHz = 1;
                }

            }
        }

        if(Controller->ActionDown.EndedDown)
        {
            GameState->GreenOffset += 1;
        }
    }   
    GameOutputSound(SoundBuffer, GameState->ToneHz);
    RenderWeirdGradient(Buffer, GameState->BlueOffset, GameState->GreenOffset);
}


/*
internal void
RenderWeirdGradient(game_offscreen_buffer *Buffer,
                    int BlueOffset, int GreenOffset)
{
    uint8 *Row = (uint8 *)Buffer->Memory;
    for(int Y = 0;Y < Buffer->Height;++Y)
    {
        uint32 *Pixel = (uint32 *)Row;
        for(int X = 0;X < Buffer->Width;++X)
        {
            uint8 Blue = (uint8)(X + BlueOffset);
            uint8 Green =(uint8)(Y + GreenOffset);
            uint8 Red = (uint8)(X + Y);

            *Pixel++ = ((Red << 16)|(Green << 8) | Blue);
            }

            Row += Buffer->Pitch;
            }
}
*/
