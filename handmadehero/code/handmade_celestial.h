#pragma once

#include "handmade_math.h"

// Positions and velocities share the same inertial axes.
struct celestial_body
{
    v2 Position; // km
    v2 Velocity; // km/s
    real64 RadiusKm;
    real64 Mu; // GM, km^3/s^2
    const char *Name;
    uint32 Color;
};

// Prescribed prograde ellipse in the map plane. The parent is at one focus.
struct body_orbit
{
    real64 SemiMajorKm, Eccentricity, PeriodSeconds;
    real64 PeriapsisAngle, MeanAnomalyAtEpoch; // radians
};

struct orbit_ellipse
{
    v2 Center, Major, Minor; // center and two oriented semiaxis vectors

    v2 Point(real64 E) const
    {
        return Center + Major * cos(E) + Minor * sin(E);
    }
};

inline orbit_ellipse
MakeOrbitEllipse(v2 Focus, const body_orbit &Orbit)
{
    real64 e = Orbit.Eccentricity;
    Assert(Orbit.SemiMajorKm > 0 && e >= 0 && e < 1);
    v2 Major = Rotate({Orbit.SemiMajorKm, 0}, Orbit.PeriapsisAngle);
    return {Focus - Major * e, Major, v2{-Major.Y, Major.X} * sqrt(1 - e * e)};
}

inline void
EvaluateBodyOrbit(celestial_body *Body, const celestial_body &Parent,
                  const body_orbit &Orbit, real64 Seconds)
{
    Assert(Orbit.PeriodSeconds > 0);
    real64 e = Orbit.Eccentricity;
    real64 Rate = 2 * Pi64 / Orbit.PeriodSeconds;
    // Solve Kepler's equation M = E - e sin(E) at absolute time. Reducing the
    // time first keeps both the live orbit and replay independent of step count.
    real64 M = remainder(Orbit.MeanAnomalyAtEpoch + Rate * remainder(Seconds, Orbit.PeriodSeconds),
                         2 * Pi64);
    real64 E = e < 0.8 ? M : copysign(Pi64, M);
    for(int I = 0; I < 16; ++I)
    {
        real64 Correction = (E - e * sin(E) - M) / (1 - e * cos(E));
        E -= Correction;
        if(fabs(Correction) < 1.e-13) break;
    }
    orbit_ellipse Path = MakeOrbitEllipse(Parent.Position, Orbit);
    Body->Position = Path.Point(E);
    real64 ERate = Rate / (1 - e * cos(E));
    Body->Velocity = Parent.Velocity + (Path.Minor * cos(E) - Path.Major * sin(E)) * ERate;
}

inline v2
GravityAt(const celestial_body &Body, v2 Position)
{
    v2 ToBody = Body.Position - Position;
    real64 Radius = Length(ToBody);
    if(Radius == 0.0) return {};
    return ToBody * (Body.Mu / (Radius * Radius * Radius));
}

// The map follows the primary. Subtract the acceleration of its origin so
// a distant body accelerates the ship and the primary together.
inline v2
ThirdBodyAcceleration(const celestial_body &Source, v2 Origin, v2 Position)
{
    v2 Offset = Source.Position - Position;
    // Until surface contact is modelled, use a uniform sphere inside the
    // secondary. This keeps the field continuous and finite during a crossing.
    real64 R = fmax(Length(Offset), Source.RadiusKm);
    v2 Direct = R > 0 ? Offset * (Source.Mu / (R * R * R)) : v2{};
    return Direct - GravityAt(Source, Origin);
}

inline bool
OnBodySurface(const celestial_body &Body, v2 Position)
{
    // A position projected onto the surface may round just outside it.
    return Length(Position - Body.Position) <= Body.RadiusKm + 1.e-8;
}
