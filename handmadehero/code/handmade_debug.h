#pragma once

#include "handmade_camera.h"
#include "handmade_font.h"
#include <stdio.h>

// Choose 1, 2 or 5 times a power of ten, keeping minor lines at least 20 px apart.
inline int
DebugGridStepKm(camera_2d Camera)
{
    real64 MinimumKm = 20.0 / Camera.PixelsPerKm;
    int Step = 1;
    while(10.0 * Step <= MinimumKm) Step *= 10;
    if(Step >= MinimumKm) return Step;
    if(2 * Step >= MinimumKm) return 2 * Step;
    if(5 * Step >= MinimumKm) return 5 * Step;
    return 10 * Step;
}

inline void
DebugDrawWorldGrid(game_offscreen_buffer *Buffer, camera_2d Camera)
{
    real64 StepKm = DebugGridStepKm(Camera);
    v2 TopLeft = ScreenToWorld(Camera, {0, 0});
    v2 BottomRight = ScreenToWorld(Camera, {(real64)Buffer->Width, (real64)Buffer->Height});

    // Index from world zero, but visit only lines inside the camera.
    int64 FirstX = (int64)ceil(TopLeft.X / StepKm);
    int64 LastX = (int64)floor(BottomRight.X / StepKm);
    int64 FirstY = (int64)ceil(BottomRight.Y / StepKm);
    int64 LastY = (int64)floor(TopLeft.Y / StepKm);
    constexpr uint32 Minor = 0x112032;
    constexpr uint32 Major = 0x203950;
    for(int64 I = FirstX; I <= LastX; ++I)
    {
        real64 X = WorldToScreen(Camera, {(real64)I * StepKm, 0}).X;
        uint32 Color = (I == 0) ? 0x377F79 : (I % 5 == 0 ? Major : Minor);
        DrawLine(Buffer, {X, 0}, {X, Buffer->Height - 1.0}, Color);
    }
    for(int64 I = FirstY; I <= LastY; ++I)
    {
        real64 Y = round(WorldToScreen(Camera, {0, (real64)I * StepKm}).Y);
        uint32 Color = (I == 0) ? 0x925449 : (I % 5 == 0 ? Major : Minor);
        DrawSpan(Buffer, (int)Y, 0, Buffer->Width, Color);
    }
}

inline void
DebugDrawScaleBar(game_offscreen_buffer *Buffer, camera_2d Camera)
{
    int StepKm = DebugGridStepKm(Camera);
    real64 StepPx = StepKm * Camera.PixelsPerKm;
    int Y = Buffer->Height - 18;
    int X = 16;
    constexpr uint32 Color = 0xA9C9E0;
    // The full bar spans five minor cells, exactly one major interval.
    DrawSpan(Buffer, Y, X, X + round(5 * StepPx) + 1, Color);
    for(int I = 0; I <= 5; ++I)
    {
        real64 Tick = X + round(I * StepPx);
        real64 Height = (I == 0 || I == 5) ? 8.0 : 4.0;
        DrawLine(Buffer, {Tick, Y - Height}, {Tick, (real64)Y}, Color);
    }

    char Label[24];
    sprintf_s(Label, "%d KM", 5 * StepKm);
    DrawBitmapText(Buffer, X, Y - 27, Label, 2, Color);
}

inline void
DebugDrawFlightHUD(game_offscreen_buffer *Buffer, const spacecraft *Ship,
                   const camera_state *View, v2 EarthPosition, real64 GravityKmPerSecondSquared)
{
    v2 Relative = Ship->Position - EarthPosition;
    real64 RadialSpeed = Dot(Ship->Velocity, NormalizeOrZero(Relative));
    const char *Mode = View->Mode == CameraShip ? "SHIP" :
                       View->Mode == CameraEarth ? "EARTH" : "FREE";

    // Screen-space overlay. Keep the readout anchored while the world moves.
    constexpr uint32 Mint = 0x4EDCA0;
    for(int Y = 14; Y < 204; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 14, 14, 336, Mint);
    DrawBitmapText(Buffer, 26, 26, "FLIGHT", 2, Mint);
    DrawBitmapText(Buffer, 178, 26, "CAM", 2, 0x7FA5C2);
    DrawBitmapText(Buffer, 226, 26, Mode, 2, 0xEDF6FF);
    DrawSpan(Buffer, 48, 26, 324, 0x284359);

    DrawBitmapText(Buffer, 26, 58,
                   "POS X\nPOS Y\nRADIUS\nSPEED\nRADIAL\nGRAVITY\nROTATION\nTURN", 2, 0x85ABC7);
    char Values[384];
    sprintf_s(Values, "%+10.2f KM\n%+10.2f KM\n%10.2f KM\n%10.3f KM/S\n"
                      "%+10.3f KM/S\n%10.3f M/S^2\n%+10.1f DEG\n%+10.1f DEG/S",
              Ship->Position.X, Ship->Position.Y, Length(Relative),
              Length(Ship->Velocity), RadialSpeed, GravityKmPerSecondSquared * 1000.0,
              Ship->Rotation * 180.0 / Pi64, Ship->AngularVelocity * 180.0 / Pi64);
    DrawBitmapText(Buffer, 128, 58, Values, 2, 0xEDF6FF);
}
