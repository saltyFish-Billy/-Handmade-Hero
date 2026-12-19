#pragma once

#include "handmade_math.h"

// Screen space: integer pixel centers, +Y down. Colors are 0x00RRGGBB.
inline uint32 *
PixelRow(game_offscreen_buffer *Buffer, int Y)
{
    return (uint32 *)((uint8 *)Buffer->Memory + (int64)Y * Buffer->Pitch);
}

// Clamp before converting to int, even for objects far outside the camera.
inline int
ClipIndex(real64 Index, int Limit)
{
    return (int)fmin(fmax(Index, 0.0), (real64)Limit);
}

// Fill a horizontal row from X0 up to, but excluding, X1.
inline void
DrawSpan(game_offscreen_buffer *Buffer, int Y, real64 X0, real64 X1, uint32 Color)
{
    if(Y < 0 || Y >= Buffer->Height) return;
    int Start = ClipIndex(ceil(X0), Buffer->Width);
    int End = ClipIndex(ceil(X1), Buffer->Width);
    uint32 *Row = PixelRow(Buffer, Y);
    for(int X = Start; X < End; ++X) Row[X] = Color;
}

inline void
ClearBuffer(game_offscreen_buffer *Buffer, uint32 Color)
{
    for(int Y = 0; Y < Buffer->Height; ++Y)
        DrawSpan(Buffer, Y, 0, Buffer->Width, Color);
}

inline void
DrawLine(game_offscreen_buffer *Buffer, v2 A, v2 B, uint32 Color, real64 DashPhase = -1.0)
{
    // A negative phase draws a solid line. Measure dashes in screen pixels.
    real64 Distance = DashPhase >= 0 ? Length(B - A) : 0;
    // DDA: walk the longer axis one pixel at a time, including both ends.
    A = {round(A.X), round(A.Y)};
    B = {round(B.X), round(B.Y)};
    bool Steep = fabs(B.Y - A.Y) > fabs(B.X - A.X);
    if(Steep)
    {
        A = {A.Y, A.X};
        B = {B.Y, B.X};
    }
    bool Reversed = A.X > B.X;
    if(Reversed)
    {
        v2 Temp = A;
        A = B;
        B = Temp;
    }

    int Width = Steep ? Buffer->Height : Buffer->Width;
    int Height = Steep ? Buffer->Width : Buffer->Height;
    int Start = ClipIndex(A.X, Width);
    int End = ClipIndex(B.X + 1.0, Width);
    real64 Slope = (A.X == B.X) ? 0.0 : (B.Y - A.Y) / (B.X - A.X);
    for(int X = Start; X < End; ++X)
    {
        if(DashPhase >= 0)
        {
            real64 T = A.X == B.X ? 0.0 : (X - A.X) / (B.X - A.X);
            if(Reversed) T = 1.0 - T;
            if(fmod(DashPhase + T * Distance, 14.0) >= 8.0) continue;
        }
        real64 Y = round(A.Y + (X - A.X) * Slope);
        if(Y >= 0 && Y < Height)
        {
            if(Steep) PixelRow(Buffer, X)[(int)Y] = Color;
            else PixelRow(Buffer, (int)Y)[X] = Color;
        }
    }
}

inline void
DrawRing(game_offscreen_buffer *Buffer, v2 Center, real64 Outer, real64 Inner, uint32 Color)
{
    if(Outer <= 0.0 || Inner >= Outer) return;
    int Start = ClipIndex(ceil(Center.Y - Outer), Buffer->Height);
    int End = ClipIndex(floor(Center.Y + Outer) + 1.0, Buffer->Height);
    for(int Y = Start; Y < End; ++Y)
    {
        real64 DY = Y - Center.Y;
        real64 DX = sqrt(fmax(0.0, Outer * Outer - DY * DY));
        real64 Left = Center.X - DX;
        real64 Right = floor(Center.X + DX) + 1.0;
        if(fabs(DY) < Inner)
        {
            // Skip the open interval inside the inner circle.
            real64 Hole = sqrt(Inner * Inner - DY * DY);
            DrawSpan(Buffer, Y, Left, floor(Center.X - Hole) + 1.0, Color);
            DrawSpan(Buffer, Y, Center.X + Hole, Right, Color);
        }
        else DrawSpan(Buffer, Y, Left, Right, Color);
    }
}

inline void
DrawCircle(game_offscreen_buffer *Buffer, v2 Center, real64 Radius, uint32 Color)
{
    if(Radius > 0.0) DrawRing(Buffer, Center, Radius + 0.5, Radius - 0.5, Color);
}

inline void
DrawFilledCircle(game_offscreen_buffer *Buffer, v2 Center, real64 Radius, uint32 Color)
{
    DrawRing(Buffer, Center, Radius, 0.0, Color);
}

inline real64
EdgeFunction(v2 A, v2 B, v2 P)
{
    return (B.X - A.X) * (P.Y - A.Y) - (B.Y - A.Y) * (P.X - A.X);
}

inline void
DrawFilledTriangle(game_offscreen_buffer *Buffer, v2 A, v2 B, v2 C, uint32 Color)
{
    if(EdgeFunction(A, B, C) == 0.0) return;
    int X0 = ClipIndex(ceil(fmin(A.X, fmin(B.X, C.X))), Buffer->Width);
    int Y0 = ClipIndex(ceil(fmin(A.Y, fmin(B.Y, C.Y))), Buffer->Height);
    int X1 = ClipIndex(floor(fmax(A.X, fmax(B.X, C.X))) + 1.0, Buffer->Width);
    int Y1 = ClipIndex(floor(fmax(A.Y, fmax(B.Y, C.Y))) + 1.0, Buffer->Height);
    for(int Y = Y0; Y < Y1; ++Y)
    {
        uint32 *Row = PixelRow(Buffer, Y);
        for(int X = X0; X < X1; ++X)
        {
            v2 P = {(real64)X, (real64)Y};
            real64 AB = EdgeFunction(A, B, P);
            real64 BC = EdgeFunction(B, C, P);
            real64 CA = EdgeFunction(C, A, P);
            // All three signs must agree. Accept either vertex order.
            if((AB >= 0 && BC >= 0 && CA >= 0) ||
               (AB <= 0 && BC <= 0 && CA <= 0)) Row[X] = Color;
        }
    }
}

inline void
DrawTriangle(game_offscreen_buffer *Buffer, v2 A, v2 B, v2 C, uint32 Color)
{
    DrawLine(Buffer, A, B, Color);
    DrawLine(Buffer, B, C, Color);
    DrawLine(Buffer, C, A, Color);
}
