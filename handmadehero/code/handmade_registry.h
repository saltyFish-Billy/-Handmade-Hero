#pragma once

#include "handmade_celestial.h"
#include <float.h>

struct body_definition
{
    const char *Name, *Parent;
    real64 RadiusKm, Mu;
    uint32 Color;
    body_orbit Orbit;
};

constexpr int
BodyIndexByName(const body_definition *Rows, int Count, const char *Name)
{
    if(!Name) return -1;
    for(int I = 0; I < Count; ++I)
    {
        const char *A = Rows[I].Name, *B = Name;
        if(!A) continue;
        while(*A && *A == *B) { ++A; ++B; }
        if(*A == *B) return I;
    }
    return -1;
}

enum class config_error { None, Name, Physical, Parent, Orbit, Surface };

template<int Count>
constexpr config_error
ValidateBodies(const body_definition (&Rows)[Count])
{
    for(int I = 0; I < Count; ++I)
    {
        const body_definition &Row = Rows[I];
        if(!Row.Name || !Row.Name[0] || BodyIndexByName(Rows, I, Row.Name) >= 0)
            return config_error::Name;
        if(!(Row.RadiusKm > 0 && Row.RadiusKm <= DBL_MAX && Row.Mu > 0 && Row.Mu <= DBL_MAX) ||
           Row.Color > 0xFFFFFF) return config_error::Physical;
        const body_orbit &O = Row.Orbit;
        if(I == 0)
        {
            if(Row.Parent) return config_error::Parent;
            if(O.SemiMajorKm || O.Eccentricity || O.PeriodSeconds || O.PeriapsisAngle || O.MeanAnomalyAtEpoch || O.Retrograde)
                return config_error::Orbit;
            continue;
        }
        int Parent = BodyIndexByName(Rows, I, Row.Parent);
        if(Parent < 0) return config_error::Parent;
        if(!(O.SemiMajorKm > 0 && O.SemiMajorKm <= DBL_MAX &&
             O.Eccentricity >= 0 && O.Eccentricity < 1 &&
             O.PeriodSeconds >= 0 && O.PeriodSeconds <= DBL_MAX &&
             O.PeriapsisAngle >= -DBL_MAX && O.PeriapsisAngle <= DBL_MAX &&
             O.MeanAnomalyAtEpoch >= -DBL_MAX && O.MeanAnomalyAtEpoch <= DBL_MAX))
            return config_error::Orbit;
        if(O.SemiMajorKm * (1 - O.Eccentricity) <= Rows[Parent].RadiusKm + Row.RadiusKm)
            return config_error::Surface;
    }
    return config_error::None;
}

// Built once when the DLL loads. The physics loop only sees resolved indices.
template<int Count>
struct body_registry
{
    body_snapshot<Count> Epoch;
    orbit_link Links[Count - 1];
    v2 OverviewCenter;
    real64 OverviewHeightKm;
    real64 HillKm[Count];

    body_snapshot<Count> At(real64 Seconds) const
    {
        body_snapshot<Count> Result = Epoch;
        Result.Evaluate(Links, Seconds);
        return Result;
    }
};

template<int Count>
inline body_registry<Count>
RegisterBodies(const body_definition (&Rows)[Count])
{
    static_assert(Count >= 2);
    body_registry<Count> Result = {};
    v2 Centers[Count] = {};
    real64 Extents[Count] = {};
    v2 Low = {}, High = {};
    for(int I = 0; I < Count; ++I)
    {
        const body_definition &Row = Rows[I];
        Result.Epoch.Bodies[I] = {{}, {}, Row.RadiusKm, Row.Mu, Row.Name, Row.Color, I};
        if(I)
        {
            int Parent = BodyIndexByName(Rows, I, Row.Parent);
            Assert(Parent >= 0);
            body_orbit Orbit = Row.Orbit;
            if(Orbit.PeriodSeconds == 0)
            {
                real64 A = Orbit.SemiMajorKm;
                Orbit.PeriodSeconds = 2 * Pi64 * A * sqrt(A / (Rows[Parent].Mu + Row.Mu));
            }
            Result.Links[I - 1] = {Parent, Orbit};
            if(Parent != 0)
                Result.HillKm[I] = Orbit.SemiMajorKm * (1 - Orbit.Eccentricity) *
                                   cbrt(Row.Mu / (3 * Rows[Parent].Mu));
            // Bound all orbital phases, including motion inherited from ancestors.
            Centers[I] = MakeOrbitEllipse(Centers[Parent], Orbit).Center;
            Extents[I] = Extents[Parent] + Orbit.SemiMajorKm;
        }
        real64 R = Extents[I] + Row.RadiusKm;
        Low = {fmin(Low.X, Centers[I].X - R), fmin(Low.Y, Centers[I].Y - R)};
        High = {fmax(High.X, Centers[I].X + R), fmax(High.Y, Centers[I].Y + R)};
    }
    Result.OverviewCenter = (Low + High) * 0.5;
    Result.OverviewHeightKm = fmax(High.X - Low.X, High.Y - Low.Y) / 0.90;
    Result.Epoch.Evaluate(Result.Links, 0);
    return Result;
}
