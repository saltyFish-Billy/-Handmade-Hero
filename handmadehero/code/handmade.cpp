#include "handmade.h"
#include "handmade_math.h"
#include "handmade_camera.h"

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

internal void
TestCamera()
{
    constexpr real64 Tolerance = 1.0e-9;
    camera_2d Camera = MakeCamera({100.0, -50.0}, 1280, 720, 18000.0);
    v2 Ship = Camera.WorldCenter + v2{7000.0, 500.0};
    v2 Pixel = WorldToScreen(Camera, Ship);
    Assert(Length(Pixel - v2{920.0, 340.0}) < Tolerance);
    Assert(Length(ScreenToWorld(Camera, Pixel) - Ship) < Tolerance);

    camera_2d Zoomed = MakeCamera(Camera.WorldCenter, 1280, 720, 9000.0);
    Assert(Length(WorldToScreen(Zoomed, Ship) - v2{1200.0, 320.0}) < Tolerance);
    real64 Radius = PlanetRadiusInPixels(Camera, 6371.0, 1.0);
    Assert(fabs(PlanetRadiusInPixels(Zoomed, 6371.0, 0.5) - Radius) < Tolerance);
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

// Clip before converting to integer pixel indices. X1 is exclusive.
internal void
DrawSpan(game_offscreen_buffer *Buffer, int Y, real64 X0, real64 X1, uint32 Color)
{
    if(Y < 0 || Y >= Buffer->Height || X1 <= 0 || X0 >= Buffer->Width) return;
    int Start = (int)ceil(fmax(0.0, X0));
    int End = (int)ceil(fmin((real64)Buffer->Width, X1));
    uint32 *Row = (uint32 *)((uint8 *)Buffer->Memory + Y * Buffer->Pitch);
    for(int X = Start; X < End; ++X) Row[X] = Color;
}

internal void
RenderScalePreview(game_offscreen_buffer *Buffer)
{
    // Tune these independently with "build.bat game".
    constexpr real64 Zoom = 0.5;
    constexpr real64 PlanetDisplayScale = 0.15;
    camera_2d Camera = MakeCamera({0.0, 0.0}, Buffer->Width, Buffer->Height, 18000.0 / Zoom);

    v2 Earth = WorldToScreen(Camera, {0.0, 0.0});
    v2 Ship = WorldToScreen(Camera, {7000.0, 0.0});
    real64 Radius = PlanetRadiusInPixels(Camera, 6371.0, PlanetDisplayScale);

    // A static distance guide, not a simulated trajectory.
    real64 GuideRadius = Length(Ship - Earth);
    for(int Y = 0; Y < Buffer->Height; ++Y)
    {
        DrawSpan(Buffer, Y, 0, Buffer->Width, 0x050B16);
        real64 DY = Y - Earth.Y;
        if(fabs(DY) <= GuideRadius)
        {
            real64 HalfWidth = sqrt(GuideRadius * GuideRadius - DY * DY);
            real64 Inner = sqrt(fmax(0.0, (GuideRadius - 1.0) * (GuideRadius - 1.0) - DY * DY));
            DrawSpan(Buffer, Y, Earth.X - HalfWidth, Earth.X - Inner, 0x365271);
            DrawSpan(Buffer, Y, Earth.X + Inner, Earth.X + HalfWidth, 0x365271);
        }
        if(fabs(DY) <= Radius)
        {
            real64 HalfWidth = sqrt(Radius * Radius - DY * DY);
            DrawSpan(Buffer, Y, Earth.X - HalfWidth, Earth.X + HalfWidth, 0x2988D8);
        }
    }

    // Fixed-size ship marker pointing along world +Y.
    for(int Row = 0; Row < 17; ++Row)
    {
        int HalfWidth = Row / 2;
        DrawSpan(Buffer, (int)Ship.Y - 8 + Row, Ship.X - HalfWidth, Ship.X + HalfWidth + 1, 0xFFFFFF);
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
        TestCamera();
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

        GameState->ToneHz = 0;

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
    constexpr bool ShowScalePreview = true;
    if(ShowScalePreview)
    {
        RenderScalePreview(Buffer);
    }
    else
    {
        const game_state *GameState = (const game_state *)Memory->PermanentStorage;
        RenderWeirdGradient(Buffer, GameState->BlueOffset, GameState->GreenOffset);
    }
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
