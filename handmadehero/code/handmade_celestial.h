#pragma once

#include "handmade_math.h"

// The single-body map keeps the primary at Position. Velocities are in km/s
// and flight is integrated relative to that body's velocity.
struct celestial_body
{
    v2 Position; // km
    v2 Velocity; // km/s
    real64 RadiusKm;
    real64 Mu; // GM, km^3/s^2
    const char *Name;
    uint32 Color;
};

inline v2
GravityAt(const celestial_body &Body, v2 Position)
{
    v2 ToBody = Body.Position - Position;
    real64 Radius = Length(ToBody);
    if(Radius == 0.0) return {};
    return ToBody * (Body.Mu / (Radius * Radius * Radius));
}

inline bool
OnBodySurface(const celestial_body &Body, v2 Position)
{
    // A position projected onto the surface may round just outside it.
    return Length(Position - Body.Position) <= Body.RadiusKm + 1.e-8;
}
