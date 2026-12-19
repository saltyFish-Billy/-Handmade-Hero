#pragma once

#include "handmade_camera.h"
#include "handmade_font.h"
#include "handmade_orbit.h"
#include <stdio.h>

constexpr int DebugPanelInset = 336;
constexpr int DebugFlightPanelsBottom = 620;
constexpr int DebugEngineBottom = 184;

// Debug-only history occupies the beginning of transient storage, outside replay snapshots.
struct debug_conservation
{
    bool Valid, Surface, Restart;
    v2 LastPosition, LastVelocity;
    orbital_invariants Reference, Current;
    real64 PeakEnergy, PeakH;
    int TimeScale, Steps;
    real64 EngineAccelMS2; // positive toward the nose, negative toward the tail
};

inline debug_conservation *
DebugConservationStorage(const game_memory *Memory)
{
    if(Memory->TransientStorageSize < sizeof(debug_conservation)) return nullptr;
    return (debug_conservation *)Memory->TransientStorage;
}

inline bool
DebugMatchesShip(const debug_conservation &Stats, const spacecraft &Ship)
{
    return Stats.Valid && Stats.LastPosition.X == Ship.Position.X &&
           Stats.LastPosition.Y == Ship.Position.Y && Stats.LastVelocity.X == Ship.Velocity.X &&
           Stats.LastVelocity.Y == Ship.Velocity.Y;
}

inline void
DebugBeginCoast(debug_conservation *Stats, const spacecraft &Ship, v2 Origin, real64 Mu)
{
    // A replay rewind may restore a different ship between updates.
    if(!DebugMatchesShip(*Stats, Ship))
    {
        *Stats = {};
        Stats->Reference = MeasureInvariants(Ship.Position - Origin, Ship.Velocity, Mu);
    }
}

inline void
DebugTrackCoast(debug_conservation *Stats, const spacecraft &Ship, v2 Origin, real64 Mu,
                real64 BodyRadius, bool Restart)
{
    v2 R = Ship.Position - Origin;
    Stats->Valid = true;
    Stats->LastPosition = Ship.Position;
    Stats->LastVelocity = Ship.Velocity;
    Stats->Current = MeasureInvariants(R, Ship.Velocity, Mu);
    Stats->Surface = Length(R) <= BodyRadius + 1.e-8;
    Stats->Restart = Restart;
    if(Restart || Stats->Surface)
    {
        Stats->Reference = Stats->Current;
        Stats->PeakEnergy = Stats->PeakH = 0;
    }
    // Absolute differences remain meaningful at escape energy and on radial paths.
    Stats->PeakEnergy = fmax(Stats->PeakEnergy, fabs(Stats->Current.Energy - Stats->Reference.Energy));
    Stats->PeakH = fmax(Stats->PeakH, fabs(Stats->Current.H - Stats->Reference.H));
}

inline void
DebugDrawConservation(game_offscreen_buffer *Buffer, const debug_conservation &Stats)
{
    const char *Status = Stats.Surface ? "SURFACE" : Stats.EngineAccelMS2 != 0 ? "BURN" :
                         Stats.Restart ? "RESET" : "COAST";
    uint32 Accent = Stats.Surface || Stats.Restart ? 0xFFA565 : 0x4EDCA0;
    for(int Y = 380; Y < 576; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 380, 14, 336, Accent);
    DrawBitmapText(Buffer, 26, 392, "CONSERVATION", 2, Accent);
    DrawBitmapText(Buffer, 226, 392, Status, 2, Accent);
    DrawSpan(Buffer, 414, 26, 324, 0x284359);
    DrawBitmapText(Buffer, 26, 424, "KINETIC\nPOTENTIAL\nENERGY\nANG MOM\nDELTA E\nPEAK E\nDELTA H\nPEAK H", 2, 0x85ABC7);
    orbital_invariants Now = Stats.Current;
    char Values[256];
    sprintf_s(Values, "%+14.6E\n%+14.6E\n%+14.6E\n%+14.6E",
              Now.Kinetic, Now.Potential, Now.Energy, Now.H);
    DrawBitmapText(Buffer, 154, 424, Values, 2, 0xEDF6FF);
    if(Stats.Surface || Stats.Restart)
        sprintf_s(Values, "            --\n            --\n            --\n            --");
    else
        sprintf_s(Values, "%+14.6E\n%14.6E\n%+14.6E\n%14.6E",
                  Now.Energy - Stats.Reference.Energy, Stats.PeakEnergy,
                  Now.H - Stats.Reference.H, Stats.PeakH);
    DrawBitmapText(Buffer, 154, 496, Values, 2, Accent);
    for(int Y = 584; Y < DebugFlightPanelsBottom; ++Y)
        DrawSpan(Buffer, Y, 14, DebugPanelInset, 0x091522);
    sprintf_s(Values, "WARP %6dX  STEPS %3d", Stats.TimeScale, Stats.Steps);
    DrawBitmapText(Buffer, 26, 595, Values, 2, 0x58E5F5);
}

inline void
DebugDrawThrustArrow(game_offscreen_buffer *Buffer, v2 Center, v2 WorldDirection)
{
    // Extend past the 36 px velocity line so both are visible when aligned.
    constexpr uint32 Color = 0xFFA565;
    v2 D = {WorldDirection.X, -WorldDirection.Y};
    v2 Side = {-D.Y, D.X};
    v2 Base = Center + D * 44;
    DrawLine(Buffer, Center + D * 12, Base, Color);
    DrawFilledTriangle(Buffer, Center + D * 53, Base + Side * 4, Base - Side * 4, Color);
}

inline void
DebugDrawEngine(game_offscreen_buffer *Buffer, real64 MassKg, real64 AccelMS2,
                real64 FuelKg, real64 FlowKgS, real64 DeltaVMS)
{
    int X = Buffer->Width - DebugPanelInset;
    if(X < 350) return;
    const char *Mode = FuelKg <= 0 ? "EMPTY" :
                       AccelMS2 > 0 ? "FORWARD" : AccelMS2 < 0 ? "REVERSE" : "IDLE";
    uint32 Accent = FuelKg <= 0 ? 0xFF664B :
                    AccelMS2 > 0 ? 0x4EDCA0 : AccelMS2 < 0 ? 0xFFA565 : 0x85ABC7;
    for(int Y = 14; Y < DebugEngineBottom; ++Y)
        DrawSpan(Buffer, Y, X, X + 322, 0x091522);
    DrawSpan(Buffer, 14, X, X + 322, Accent);
    DrawBitmapText(Buffer, X + 12, 26, "ENGINE", 2, Accent);
    DrawBitmapText(Buffer, X + 180, 26, Mode, 2, Accent);
    DrawSpan(Buffer, 48, X + 12, X + 310, 0x284359);
    DrawBitmapText(Buffer, X + 12, 58, "MASS\nTHRUST\nACCEL\nFUEL\nFLOW", 2, 0x85ABC7);
    char Values[128];
    sprintf_s(Values, "%10.2f KG\n%10.2f KN\n%10.2f M/S^2\n%10.2f KG\n%10.2f KG/S",
              MassKg, fabs(AccelMS2) * MassKg * 0.001, fabs(AccelMS2), FuelKg, FlowKgS);
    DrawBitmapText(Buffer, X + 114, 58, Values, 2, 0xEDF6FF);
    DrawSpan(Buffer, 152, X + 12, X + 310, 0x284359);
    uint32 DeltaColor = FuelKg > 0 ? 0x58E5F5 : 0xFF664B;
    DrawBitmapText(Buffer, X + 12, 161, "DELTA-V", 2, DeltaColor);
    sprintf_s(Values, "%10.2f M/S", DeltaVMS);
    DrawBitmapText(Buffer, X + 114, 161, Values, 2, DeltaColor);
}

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

inline void
DebugDrawOrbitHUD(game_offscreen_buffer *Buffer, v2 R, v2 V, real64 Mu, real64 BodyRadius)
{
    orbit_info Orbit = MeasureOrbit(R, V, Mu);
    bool Surface = Length(R) <= BodyRadius + 1.e-8;
    bool Impact = Orbit.PeriapsisKm <= BodyRadius && (Orbit.Bound || Dot(R, V) < 0);
    const char *Status = Surface ? "SURFACE" : Impact ? "IMPACT" :
                         !Orbit.Bound ? "ESCAPE" :
                         Orbit.Eccentricity < CircularEccentricity ? "CIRCULAR" : "ELLIPSE";
    uint32 Accent = (Surface || Impact) ? 0xFFA565 : 0x4EDCA0;
    for(int Y = 212; Y < 372; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 212, 14, 336, Accent);
    DrawBitmapText(Buffer, 26, 224, "ORBIT", 2, Accent);
    DrawBitmapText(Buffer, 218, 224, Status, 2, Accent);
    DrawSpan(Buffer, 246, 26, 324, 0x284359);
    DrawBitmapText(Buffer, 26, 256, "CIRC V\nESC V\nECC\nPERI R\nAPO R\nPERIOD", 2, 0x85ABC7);

    char Values[128];
    sprintf_s(Values, "%10.5f KM/S\n%10.5f KM/S", Orbit.CircularSpeed, Orbit.EscapeSpeed);
    DrawBitmapText(Buffer, 128, 256, Values, 2, 0xEDF6FF);
    auto Row = [&](int Y, bool Available, real64 Value, const char *Unit, int Precision)
    {
        // Switch to scientific notation for very long orbits near escape.
        if(!Available) sprintf_s(Values, "%10s", "--");
        else if(Value >= 1.e7) sprintf_s(Values, "%10.2E %s", Value, Unit);
        else sprintf_s(Values, "%10.*f %s", Precision, Value, Unit);
        DrawBitmapText(Buffer, 128, Y, Values, 2, 0xEDF6FF);
    };
    bool Closed = Orbit.Bound && !Impact && !Surface;
    Row(292, !Surface, Orbit.Eccentricity, "", 6);
    Row(310, !Surface, Orbit.PeriapsisKm, "KM", 2);
    Row(328, Closed, Orbit.ApoapsisKm, "KM", 2);
    Row(346, Closed, Orbit.PeriodSeconds / 60.0, "MIN", 2);
}
