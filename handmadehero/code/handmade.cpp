#include "handmade.h"
#include "handmade_math.h"
#include "handmade_camera.h"
#include "handmade_render.h"
#if HANDMADE_INTERNAL
#include "handmade_debug.h"
#endif

constexpr bool ShowScalePreview = true;
constexpr real64 Pi64 = 3.14159265358979323846;
constexpr v2 EarthPosition = {0.0, 0.0};
constexpr spacecraft InitialShip = {{7000.0, 0.0}, {0.0, 7.546}, 0.0, 0.0};
constexpr camera_state DefaultCamera = {EarthPosition, 36000.0, CameraEarth};

internal bool
WasPressed(game_button_state Button)
{
    // A quick press and release may both arrive before the next update.
    return Button.HalfTransitionCount >= 2 ||
           (Button.HalfTransitionCount == 1 && Button.EndedDown);
}

internal void
UpdateCamera(camera_state *Camera, const game_input *Input, v2 ShipPosition, real64 DeltaTime)
{
    const game_controller_input &Keys = Input->Controllers[0];
    v2 Pan = {};
    if(Keys.IsConnected)
    {
        Pan.X = Keys.ActionRight.EndedDown - Keys.ActionLeft.EndedDown;
        Pan.Y = Keys.ActionUp.EndedDown - Keys.ActionDown.EndedDown;
    }
    real64 ZoomAxis = 0.0;
    bool SwitchTarget = false;
    for(const game_controller_input &Controller : Input->Controllers)
    {
        if(!Controller.IsConnected) continue;
        if(WasPressed(Controller.Start))
        {
            *Camera = DefaultCamera;
            return;
        }
        if(WasPressed(Controller.Back)) SwitchTarget = true;
        Pan.X += Controller.StickAverageX;
        Pan.Y += Controller.StickAverageY;
        ZoomAxis += Controller.RightShoulder.EndedDown - Controller.LeftShoulder.EndedDown;
    }

    // One second on E or four wheel steps halves the visible height.
    if(ZoomAxis != 0.0 || Input->WheelSteps != 0.0f)
    {
        ZoomAxis = fmax(-1.0, fmin(1.0, ZoomAxis));
        real64 ZoomSteps = ZoomAxis * DeltaTime + 0.25 * Input->WheelSteps;
        real64 Height = Camera->ViewHeightKm * exp2(-ZoomSteps);
        Camera->ViewHeightKm = fmax(1125.0, fmin(Height, 144000.0));
    }

    if(SwitchTarget)
        Camera->Mode = (Camera->Mode == CameraShip) ? CameraEarth : CameraShip;

    // Start free panning from the current target, even when it is moving.
    if(Camera->Mode == CameraEarth) Camera->WorldCenter = EarthPosition;
    if(Camera->Mode == CameraShip) Camera->WorldCenter = ShipPosition;
    v2 Drag = Input->MouseDrag;
    if(!SwitchTarget && (Pan.X != 0 || Pan.Y != 0 || Drag.X != 0 || Drag.Y != 0))
    {
        Camera->Mode = CameraFree;
        // Cap diagonals without turning a partial stick deflection into full speed.
        if(Dot(Pan, Pan) > 1.0) Pan = NormalizeOrZero(Pan);
        real64 DistanceKm = 0.5 * Camera->ViewHeightKm * DeltaTime;
        Camera->WorldCenter = Camera->WorldCenter + Pan * DistanceKm;
        // Drag is already a displacement. Move the map with the cursor.
        Camera->WorldCenter = Camera->WorldCenter + v2{-Drag.X, Drag.Y} * Camera->ViewHeightKm;
    }
}

internal void
UpdateShipRotation(spacecraft *Ship, const game_input *Input, real64 DeltaTime)
{
    real64 Turn = 0.0;
    for(const game_controller_input &Controller : Input->Controllers)
    {
        if(!Controller.IsConnected) continue;

        Turn += Controller.MoveLeft.EndedDown - Controller.MoveRight.EndedDown;
    }

    // Integrate once per tick, even if several devices are active.
    constexpr real64 MaxTurnRate = Pi64; // 180 degrees per second
    Turn = fmax(-1.0, fmin(Turn, 1.0));
    Ship->AngularVelocity = Turn * MaxTurnRate;
    Ship->Rotation = remainder(Ship->Rotation + Ship->AngularVelocity * DeltaTime, 2.0 * Pi64);
}

internal void
UpdateFlight(spacecraft *Ship, const game_input *Input, real64 DeltaTime)
{
    real64 TimeScale = 1.0;
    for(const game_controller_input &Controller : Input->Controllers)
    {
        if(!Controller.IsConnected) continue;
        if(WasPressed(Controller.MoveDown))
        {
            *Ship = InitialShip;
            return;
        }
        if(Controller.MoveUp.EndedDown) TimeScale = 100.0;
    }

    // Keep steering responsive at normal speed during fast-forward.
    UpdateShipRotation(Ship, Input, DeltaTime);
    real64 FlightSeconds = DeltaTime * TimeScale;
    Ship->Position = Ship->Position + Ship->Velocity * FlightSeconds;
}

// Local marker coordinates are in pixels with +Y forward. Flip Y only for display.
internal v2
ShipVertexToScreen(v2 Center, v2 Local, real64 Rotation)
{
    v2 Offset = Rotate(Local, Rotation);
    return Center + v2{Offset.X, -Offset.Y};
}

#if HANDMADE_SLOW
internal void
TestShipRotation()
{
    constexpr real64 Tolerance = 1.0e-9;
    spacecraft Ship = {{7000.0, 0.0}, {0.0, 7.546}};
    game_input Input = {};
    game_controller_input *Keyboard = GetController(&Input, 0);
    Keyboard->IsConnected = true;
    Keyboard->MoveLeft.EndedDown = true;
    for(int Tick = 0; Tick < 30; ++Tick)
        UpdateShipRotation(&Ship, &Input, 1.0 / 60.0);

    v2 Nose = ShipVertexToScreen({100, 100}, {0, 8}, Ship.Rotation);
    Assert(Length(Nose - v2{92, 100}) < Tolerance);
    Keyboard->MoveLeft.EndedDown = false;
    UpdateShipRotation(&Ship, &Input, 1.0 / 60.0);
    Assert(Ship.AngularVelocity == 0.0 && fabs(Ship.Rotation - Pi64 / 2.0) < Tolerance);

    game_controller_input *Pad = GetController(&Input, 1);
    Pad->IsConnected = true;
    Pad->IsAnalog = true;
    Pad->StickAverageX = 0.5f;
    UpdateShipRotation(&Ship, &Input, 1.0 / 60.0);
    Assert(Ship.AngularVelocity == 0.0);
    Pad->MoveRight.EndedDown = true;
    for(int Tick = 0; Tick < 30; ++Tick)
        UpdateShipRotation(&Ship, &Input, 1.0 / 60.0);
    Assert(fabs(Ship.Rotation) < Tolerance);
    Assert(Ship.Position.X == 7000.0 && Ship.Velocity.Y == 7.546);
}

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

    // Ten seconds of coasting while turning must still follow the initial velocity.
    spacecraft Coasting = InitialShip;
    game_input Input = {};
    Input.Controllers[0].IsConnected = true;
    Input.Controllers[0].MoveLeft.EndedDown = true;
    for(int Tick = 0; Tick < 1200; ++Tick)
        UpdateFlight(&Coasting, &Input, 1.0 / 120.0);
    Assert(Coasting.Position.X == Ship.X);
    Assert(fabs(Coasting.Position.Y - 75.46) < Tolerance);
    Assert(Coasting.Velocity.X == 0.0 && Coasting.Velocity.Y == 7.546);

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

internal void
TestCameraControls()
{
    camera_state View = DefaultCamera;
    game_input Input = {};
    game_controller_input *Keys = GetController(&Input, 0);
    Keys->IsConnected = true;
    Keys->Back.HalfTransitionCount = 2;
    Input.WheelSteps = 4;
    UpdateCamera(&View, &Input, {7000, 0}, 1.0 / 60.0);
    Assert(View.Mode == CameraShip && View.ViewHeightKm == 18000.0);

    Keys->Back.HalfTransitionCount = 0;
    Input.WheelSteps = 0;
    UpdateCamera(&View, &Input, {7000, 10}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7000 && View.WorldCenter.Y == 10);

    Keys->ActionRight.EndedDown = true;
    UpdateCamera(&View, &Input, {7000, 10}, 1.0 / 60.0);
    Assert(View.Mode == CameraFree && View.WorldCenter.X == 7150);
    Keys->ActionRight.EndedDown = false;
    UpdateCamera(&View, &Input, {8000, 20}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7150 && View.WorldCenter.Y == 10);

    game_controller_input *Pad = GetController(&Input, 1);
    Pad->IsConnected = true;
    Pad->ActionDown.EndedDown = true;
    Pad->StickAverageX = 0.5f;
    UpdateCamera(&View, &Input, {}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7225 && View.WorldCenter.Y == 10);

    Pad->StickAverageX = 0.0f;
    Input.MouseDrag = {0.25, -0.5};
    UpdateCamera(&View, &Input, {}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 2725 && View.WorldCenter.Y == -8990);
}

internal void
TestDrawing()
{
    // Five visible columns plus one padding pixel per row.
    uint32 Pixels[5][6] = {};
    game_offscreen_buffer Buffer = {Pixels, 5, 5, (int)sizeof(Pixels[0])};
    ClearBuffer(&Buffer, 1);
    DrawLine(&Buffer, {2, 8}, {2, -3}, 2);
    Assert(Pixels[0][2] == 2 && Pixels[4][2] == 2);
    DrawCircle(&Buffer, {2, 2}, 2, 3);
    Assert(Pixels[2][2] == 2 && Pixels[2][4] == 3);
    DrawFilledCircle(&Buffer, {0, 0}, 2, 4);
    Assert(Pixels[0][0] == 4 && Pixels[2][2] == 2);
    DrawFilledTriangle(&Buffer, {2, 0}, {-2, 4}, {6, 4}, 5);
    Assert(Pixels[2][2] == 5 && Pixels[0][4] == 1);
    DrawTriangle(&Buffer, {2, 0}, {6, 4}, {-2, 4}, 6);
    Assert(Pixels[2][2] == 5 && Pixels[4][4] == 6);
    for(int Y = 0; Y < 5; ++Y) Assert(Pixels[Y][5] == 0);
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

internal void
RenderScalePreview(game_offscreen_buffer *Buffer, const spacecraft *Ship, const camera_state *View)
{
    constexpr real64 PlanetDisplayScale = 0.15;
    camera_2d Camera = MakeCamera(View->WorldCenter, Buffer->Width, Buffer->Height, View->ViewHeightKm);

    v2 Earth = WorldToScreen(Camera, EarthPosition);
    v2 Center = WorldToScreen(Camera, Ship->Position);
    real64 Radius = PlanetRadiusInPixels(Camera, 6371.0, PlanetDisplayScale);

    ClearBuffer(Buffer, 0x050B16);
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowGrid) DebugDrawWorldGrid(Buffer, Camera);
#endif
    // The guide stays at launch radius. The straight trail is exact during coasting.
    v2 Launch = WorldToScreen(Camera, InitialShip.Position);
    DrawCircle(Buffer, Earth, Length(Launch - Earth), 0x365271);
    DrawLine(Buffer, Launch, Center, 0xE3A550);
    DrawFilledCircle(Buffer, Earth, Radius, 0x2988D8);

    // The velocity indicator stays independent of the ship's heading.
    v2 Direction = NormalizeOrZero(Ship->Velocity);
    v2 Tip = Center + v2{Direction.X, -Direction.Y} * 36.0;
    DrawLine(Buffer, Center, Tip, 0x4EDCA0);

    // Rotate the original local vertices, keeping the marker size independent of zoom.
    v2 Nose = ShipVertexToScreen(Center, {0, 8}, Ship->Rotation);
    v2 Left = ShipVertexToScreen(Center, {-8, -8}, Ship->Rotation);
    v2 Right = ShipVertexToScreen(Center, {8, -8}, Ship->Rotation);
    DrawFilledTriangle(Buffer, Nose, Left, Right, 0xFFFFFF);
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowGrid) DebugDrawScaleBar(Buffer, Camera);
#endif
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
        TestCameraControls();
        TestDrawing();
        TestShipRotation();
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
        GameState->Ship = InitialShip;
        GameState->Camera = DefaultCamera;

        Memory->IsInitialized = true;
    }
}

extern "C" __declspec(dllexport)
GAME_UPDATE(GameUpdate)
{
    Assert(Memory->IsInitialized);
    Assert((&Input->Controllers[0].Terminator - &Input->Controllers[0].Buttons[0]) == (ArrayCount(Input->Controllers[0].Buttons)));
    game_state *GameState = (game_state *)Memory->PermanentStorage;
    if(ShowScalePreview)
    {
        UpdateFlight(&GameState->Ship, Input, DeltaTime);
        UpdateCamera(&GameState->Camera, Input, GameState->Ship.Position, DeltaTime);
        return;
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
    if(GameState->ToneHz > 20000) GameState->ToneHz = 20000;
}

extern "C" __declspec(dllexport)
GAME_RENDER(GameRender)
{
    const game_state *GameState = (const game_state *)Memory->PermanentStorage;
    if(ShowScalePreview)
    {
        RenderScalePreview(Buffer, &GameState->Ship, &GameState->Camera);
    }
    else
    {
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
