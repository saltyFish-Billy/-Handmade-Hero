#include "handmade.h"
#include "handmade_math.h"

#if HANDMADE_SLOW
internal void
TestFlightVectors()
{
    constexpr real64 Tolerance = 1.0e-10;
    v2 Earth = {0.0, 0.0};
    v2 Ship = {7000.0, 0.0}; // km
    v2 Velocity = {0.0, 7.546}; // km/s

    v2 ToEarth = Earth - Ship;
    Assert(Length(ToEarth) == 7000.0);
    Assert(Dot(ToEarth, Velocity) == 0.0);
    Assert(NormalizeOrZero(ToEarth).X == -1.0);
    Assert(Length(NormalizeOrZero({})) == 0.0);

    // Coast for ten seconds without gravity or thrust.
    v2 NextPosition = Ship + Velocity * 10.0;
    Assert(NextPosition.X == Ship.X);
    Assert(fabs(NextPosition.Y - 75.46) < Tolerance);

    real64 QuarterTurn = 0.5 * acos(-1.0);
    v2 Heading = Rotate({1.0, 0.0}, QuarterTurn);
    Assert(Length(Heading - NormalizeOrZero(Velocity)) < Tolerance);
}
#endif

extern "C" __declspec(dllexport)
GAME_GET_SOUND_SAMPLES(GameGetSoundSamples)
{
    game_state *State = (game_state *)Memory->PermanentStorage;
    const int16 ToneVolume = 2000;
    const real32 PhaseStep = 2.0f * Pi32 * (real32)State->ToneHz /
                             (real32)SoundBuffer->SamplesPerSecond;
    real32 tSine = State->AudioPhase;

    int16 *SampleOut = SoundBuffer->Samples;
    for(int SampleIndex = 0;
        SampleIndex < SoundBuffer->SampleCount;
        ++SampleIndex)
    {
        real32 SineValue = sinf(tSine);
        int16 SampleValue = (int16)(SineValue * ToneVolume);

        *SampleOut++ = SampleValue;
        *SampleOut++ = SampleValue;

        tSine += PhaseStep;
        if(tSine >= 2.0f * Pi32) tSine -= 2.0f * Pi32;
    }
    State->AudioPhase = tSine;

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
GAME_INITIALIZE(GameInitialize)
{
    Assert(sizeof(game_state) <= Memory->PermanentStorageSize);

    game_state *GameState = (game_state *)Memory->PermanentStorage;
    if(!Memory->IsInitialized)
    {
#if HANDMADE_SLOW
        TestFlightVectors();
#endif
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

        Memory->IsInitialized = true;
    }
}

extern "C" __declspec(dllexport)
GAME_UPDATE(GameUpdate)
{
    Assert(Memory->IsInitialized);
    Assert((&Input->Controllers[0].Terminator - &Input->Controllers[0].Buttons[0]) == (ArrayCount(Input->Controllers[0].Buttons)));
    game_state *GameState = (game_state *)Memory->PermanentStorage;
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
    if(GameState->ToneHz > 20000) GameState->ToneHz = 20000;
}

extern "C" __declspec(dllexport)
GAME_RENDER(GameRender)
{
    const game_state *GameState = (const game_state *)Memory->PermanentStorage;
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
