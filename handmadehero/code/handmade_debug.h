#pragma once

#include "handmade_camera.h"
#include "handmade_render.h"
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

// Tiny 5x7 glyphs for the distance label, one five-bit mask per row.
inline void
DebugDrawScaleBar(game_offscreen_buffer *Buffer, camera_2d Camera)
{
    static const uint8 Glyphs[][7] = {
        {14,17,17,17,17,17,14}, {4,12,4,4,4,4,14},   // 0, 1
        {14,17,1,2,4,8,31},     {30,1,1,14,1,1,30},  // 2, 3
        {2,6,10,18,31,2,2},     {31,16,16,30,1,1,30}, // 4, 5
        {14,16,16,30,17,17,14}, {31,1,2,4,8,8,8},    // 6, 7
        {14,17,17,14,17,17,14}, {14,17,17,15,1,1,14}, // 8, 9
        {17,18,20,24,20,18,17}, {17,27,21,21,17,17,17} // K, M
    };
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
    for(const char *At = Label; *At; ++At, X += 12)
    {
        if(*At == ' ') continue;
        int Glyph = (*At == 'K') ? 10 : (*At == 'M') ? 11 : *At - '0';
        for(int Row = 0; Row < 7; ++Row)
        {
            for(int Col = 0; Col < 5; ++Col)
            {
                if(!(Glyphs[Glyph][Row] & (16 >> Col))) continue;
                int Left = X + 2 * Col;
                int Top = Y - 27 + 2 * Row;
                DrawSpan(Buffer, Top, Left, Left + 2, Color);
                DrawSpan(Buffer, Top + 1, Left, Left + 2, Color);
            }
        }
    }
}
