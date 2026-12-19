#pragma once

#include "handmade_math.h"

struct camera_2d
{
    v2 WorldCenter;  // km
    v2 ScreenCenter; // backbuffer pixels
    real64 PixelsPerKm;
};

inline camera_2d
MakeCamera(v2 WorldCenter, int Width, int Height, real64 ViewHeightKm)
{
    Assert(Width > 0 && Height > 0 && ViewHeightKm > 0.0);
    return {WorldCenter, {0.5 * Width, 0.5 * Height}, Height / ViewHeightKm};
}

inline v2
WorldToScreen(camera_2d Camera, v2 World)
{
    // World +Y points up. Rows in our Win32 backbuffer run down.
    v2 Relative = World - Camera.WorldCenter;
    return Camera.ScreenCenter + v2{Relative.X, -Relative.Y} * Camera.PixelsPerKm;
}

inline bool
InCameraView(camera_2d Camera, v2 World)
{
    v2 Pixel = WorldToScreen(Camera, World);
    return Pixel.X >= 0 && Pixel.X < 2 * Camera.ScreenCenter.X &&
           Pixel.Y >= 0 && Pixel.Y < 2 * Camera.ScreenCenter.Y;
}

inline v2
ScreenToWorld(camera_2d Camera, v2 Screen)
{
    v2 Relative = Screen - Camera.ScreenCenter;
    return Camera.WorldCenter + v2{Relative.X, -Relative.Y} * (1.0 / Camera.PixelsPerKm);
}

inline real64
PlanetRadiusInPixels(camera_2d Camera, real64 RadiusKm, real64 DisplayScale)
{
    return RadiusKm * Camera.PixelsPerKm * DisplayScale;
}
