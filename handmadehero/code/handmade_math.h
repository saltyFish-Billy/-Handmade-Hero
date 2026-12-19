#pragma once

#include "handmade.h"

constexpr real64 Pi64 = 3.14159265358979323846;

inline v2
operator+(v2 A, v2 B)
{
    return {A.X + B.X, A.Y + B.Y};
}

inline v2
operator-(v2 A, v2 B)
{
    return {A.X - B.X, A.Y - B.Y};
}

inline v2
operator*(v2 V, real64 Scale)
{
    return {V.X * Scale, V.Y * Scale};
}

inline v2
operator*(real64 Scale, v2 V)
{
    return V * Scale;
}

inline real64
Dot(v2 A, v2 B)
{
    return A.X * B.X + A.Y * B.Y;
}

inline real64
Length(v2 V)
{
    return hypot(V.X, V.Y);
}

// A stationary ship has no velocity direction.
inline v2
NormalizeOrZero(v2 V)
{
    real64 Magnitude = Length(V);
    if(Magnitude == 0.0) return {};
    return {V.X / Magnitude, V.Y / Magnitude};
}

// Positive angles rotate counterclockwise in world space (+Y up).
inline v2
Rotate(v2 V, real64 Radians)
{
    real64 C = cos(Radians);
    real64 S = sin(Radians);
    return {C * V.X - S * V.Y, S * V.X + C * V.Y};
}
