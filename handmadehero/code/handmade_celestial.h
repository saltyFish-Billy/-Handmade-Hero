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
    int Index; // stable within the configured snapshot
};

// Prescribed ellipse in the map plane. The parent is at one focus.
struct body_orbit
{
    real64 SemiMajorKm, Eccentricity, PeriodSeconds;
    real64 PeriapsisAngle, MeanAnomalyAtEpoch; // radians
    bool Retrograde = false;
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
    // Reverse the minor axis so both position and its derivative run backwards.
    real64 Scale = sqrt(1 - e * e);
    return {Focus - Major * e, Major, v2{-Major.Y, Major.X} * (Orbit.Retrograde ? -Scale : Scale)};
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
    // Keep the endpoint acceleration finite before the swept collision check.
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

// Index zero is the stationary origin. Each other body follows an earlier
// parent, so one forward pass resolves even a planet with its own moons.
struct orbit_link
{
    int Parent;
    body_orbit Orbit;
};

struct gravity_sources
{
    const celestial_body *Bodies;
    int Count;

    v2 Tide(v2 Origin, v2 Position) const
    {
        v2 Sum = {};
        for(int I = 0; I < Count; ++I)
            Sum = Sum + ThirdBodyAcceleration(Bodies[I], Origin, Position);
        return Sum;
    }

    real64 LimitStep(v2 Position, v2 Velocity, real64 Dt) const
    {
        for(int I = 0; I < Count; ++I)
        {
            const celestial_body &Source = Bodies[I];
            real64 Distance = fmax(Source.RadiusKm, Length(Position - Source.Position));
            real64 Speed = fmax(Length(Velocity - Source.Velocity), sqrt(Source.Mu / Distance));
            if(Speed > 0) Dt = fmin(Dt, 0.01 * Distance / Speed);
        }
        return Dt;
    }
};

template<int Count>
struct body_snapshot
{
    celestial_body Bodies[Count];

    gravity_sources Sources() const { return {Bodies + 1, Count - 1}; }

    void Evaluate(const orbit_link (&Links)[Count - 1], real64 Seconds)
    {
        for(int I = 1; I < Count; ++I)
        {
            const orbit_link &Link = Links[I - 1];
            Assert(Link.Parent >= 0 && Link.Parent < I);
            EvaluateBodyOrbit(Bodies + I, Bodies[Link.Parent], Link.Orbit, Seconds);
        }
    }

    int DominantBody(v2 Position, int Exclude = -1) const
    {
        int Best = 0;
        real64 Strongest = -1;
        for(int I = 0; I < Count; ++I)
        {
            if(I == Exclude) continue;
            const celestial_body &Body = Bodies[I];
            v2 R = Position - Body.Position;
            real64 Acceleration = Body.Mu / fmax(Dot(R, R), Body.RadiusKm * Body.RadiusKm);
            if(Acceleration > Strongest)
            {
                Best = I;
                Strongest = Acceleration;
            }
        }
        return Best;
    }

    real64 NearestDistance(v2 Position) const
    {
        real64 Distance = Length(Position - Bodies[0].Position);
        for(int I = 1; I < Count; ++I)
            Distance = fmin(Distance, Length(Position - Bodies[I].Position));
        return Distance;
    }
};

// Sweep in each body's moving frame. Select the earliest contact even
// when the segment exits the disk before the end of the physics step.
struct body_contact
{
    real64 Fraction = 2;
    v2 Normal = {};
    int Index = -1;

    void Check(int BodyIndex, v2 From, v2 To, real64 Radius)
    {
        v2 Delta = To - From;
        real64 D2 = Dot(Delta, Delta);
        real64 U = D2 > 0 ? fmin(1.0, fmax(0.0, -Dot(From, Delta) / D2)) : 0;
        v2 Closest = From + Delta * U;
        real64 Depth = Radius * Radius - Dot(Closest, Closest);
        if(Depth < 0) return;
        // Solve on the infinite line, not at the clamped endpoint.
        real64 Entry = 0;
        if(D2 > 0 && Dot(From, From) > Radius * Radius)
        {
            real64 Projection = -Dot(From, Delta) / D2;
            v2 Perpendicular = From + Delta * Projection;
            Entry = fmax(0.0, Projection - sqrt(fmax(0.0,
                (Radius * Radius - Dot(Perpendicular, Perpendicular)) / D2)));
        }
        if(Entry >= Fraction) return;
        Fraction = Entry;
        Index = BodyIndex;
        Normal = NormalizeOrZero(From + Delta * Entry);
        if(Dot(Normal, Normal) == 0) Normal = {1, 0};
    }
};
