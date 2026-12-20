#pragma once

#include "handmade_celestial.h"

inline v2
CircularVelocity(v2 R, real64 Mu)
{
    real64 Radius = Length(R);
    if(Radius <= 0 || Mu <= 0) return {};
    return v2{-R.Y, R.X} * (sqrt(Mu / Radius) / Radius);
}

constexpr real64 CircularEccentricity = 1.e-6;

// Invert the rocket equation for the total mass before this burn.
inline real64
FuelForDeltaV(real64 MassKg, real64 DeltaVMS, real64 ExhaustMS)
{
    return -MassKg * expm1(-fabs(DeltaVMS) / ExhaustMS);
}

struct hohmann_transfer
{
    real64 DepartureMS, ArrivalMS;
    real64 TransferSeconds;
    real64 FirstFuelKg, SecondFuelKg;
    real64 FirstSeconds, SecondSeconds;
    bool Feasible;
};

// Two coplanar circular orbits. Positive delta-v is prograde, negative is retrograde.
inline hohmann_transfer
PlanHohmann(real64 FromKm, real64 ToKm, real64 Mu, real64 DryKg, real64 FuelKg,
            real64 ExhaustMS, real64 ThrustN)
{
    hohmann_transfer Plan = {};
    if(FromKm <= 0 || ToKm <= 0 || Mu <= 0 || DryKg <= 0 || FuelKg < 0 || ExhaustMS <= 0)
        return Plan;
    real64 A = (FromKm + ToKm) * 0.5;
    Plan.DepartureMS = 1000.0 * sqrt(Mu / FromKm) * (sqrt(ToKm / A) - 1.0);
    Plan.ArrivalMS = 1000.0 * sqrt(Mu / ToKm) * (1.0 - sqrt(FromKm / A));
    Plan.TransferSeconds = Pi64 * A * sqrt(A / Mu);

    // Invert the rocket equation, starting the second burn at the reduced mass.
    real64 MassKg = DryKg + FuelKg;
    Plan.FirstFuelKg = FuelForDeltaV(MassKg, Plan.DepartureMS, ExhaustMS);
    Plan.SecondFuelKg = FuelForDeltaV(MassKg - Plan.FirstFuelKg, Plan.ArrivalMS, ExhaustMS);
    if(ThrustN > 0)
    {
        real64 Flow = ThrustN / ExhaustMS;
        Plan.FirstSeconds = Plan.FirstFuelKg / Flow;
        Plan.SecondSeconds = Plan.SecondFuelKg / Flow;
        Plan.Feasible = Plan.FirstFuelKg + Plan.SecondFuelKg <= FuelKg;
    }
    return Plan;
}

// One impulse along the current velocity. At the requested apsis the radial
// speed is zero. Equate specific energy there and at the node using h = b*v,
// where b is the perpendicular distance from the origin to the velocity line.
inline delta_v_mode
SolveNodeDeltaV(v2 R, v2 V, real64 TargetKm, real64 Mu, real64 *DeltaVMS)
{
    *DeltaVMS = 0;
    real64 Radius = Length(R);
    real64 Speed = Length(V);
    if(Radius <= 0 || Speed <= 0 || TargetKm <= 0 || Mu <= 0)
        return delta_v_mode::Unavailable;

    // A finite first burn can miss the target ring by a few hundred metres.
    // At that apsis, match the local circular speed instead of dividing by ~0.
    // Keep one-kilometre changes selectable when starting nearly circular.
    real64 ToleranceKm = fabs(sqrt(Mu / Radius) - Speed) < 0.0001 ? 0.05 : 1.0;
    if(fabs(Radius - TargetKm) <= ToleranceKm && fabs(Dot(R, V) / Radius) < 0.001)
    {
        *DeltaVMS = 1000.0 * (sqrt(Mu / Radius) - Speed);
        return delta_v_mode::Circularize;
    }

    real64 B = fabs(R.X * V.Y - R.Y * V.X) / Speed;
    real64 Denominator = (TargetKm - B) * (TargetKm + B);
    if(B == 0 || (TargetKm - Radius) * Denominator <= 0)
        return delta_v_mode::Unavailable;
    real64 SpeedSq = (2.0 * Mu / Radius) * TargetKm * (TargetKm - Radius) / Denominator;
    if(SpeedSq <= 0 || SpeedSq >= 2.0 * Mu / Radius)
        return delta_v_mode::Unavailable;
    *DeltaVMS = 1000.0 * (sqrt(SpeedSq) - Speed);
    return delta_v_mode::TargetRadius;
}

// Per unit mass, with distances in km and time in seconds.
struct orbital_invariants
{
    real64 Kinetic, Potential, Energy; // km^2/s^2
    real64 H; // signed angular momentum, km^2/s
};

inline orbital_invariants
MeasureInvariants(v2 R, v2 V, real64 Mu)
{
    real64 Radius = Length(R);
    if(Radius <= 0 || Mu <= 0) return {};
    real64 K = 0.5 * Dot(V, V);
    real64 U = -Mu / Radius;
    return {K, U, K + U, R.X * V.Y - R.Y * V.X};
}

// Instantaneous two-body orbit. R and V are relative to the central body.
inline orbit_info
MeasureOrbit(v2 R, v2 V, real64 Mu)
{
    orbit_info Orbit = {};
    real64 Radius = Length(R);
    if(Radius <= 0 || Mu <= 0) return Orbit;
    real64 Potential = Mu / Radius;
    Orbit.CircularSpeed = sqrt(Potential);
    Orbit.EscapeSpeed = sqrt(2.0 * Potential);

    real64 SpeedSq = Dot(V, V);
    real64 Energy = 0.5 * SpeedSq - Potential;
    real64 H = R.X * V.Y - R.Y * V.X;
    v2 E = (R * (SpeedSq - Potential) - V * Dot(R, V)) * (1.0 / Mu);
    Orbit.Eccentricity = Length(E);
    if(Orbit.Eccentricity >= CircularEccentricity)
        Orbit.PeriapsisDirection = E * (1.0 / Orbit.Eccentricity);
    Orbit.PeriapsisKm = H * H / (Mu * (1.0 + Orbit.Eccentricity));
    // Treat roundoff at escape speed as an open trajectory.
    Orbit.Bound = Energy < -1.e-12 * Potential;
    if(Orbit.Bound && H != 0.0)
    {
        real64 A = -Mu / (2.0 * Energy);
        Orbit.ApoapsisKm = A * (1.0 + Orbit.Eccentricity);
        Orbit.PeriodSeconds = 2.0 * Pi64 * A * sqrt(A / Mu);
    }
    return Orbit;
}

inline orbit_info
MeasureOrbit(const celestial_body &Body, const spacecraft &Ship)
{
    return MeasureOrbit(Ship.Position - Body.Position, Ship.Velocity - Body.Velocity, Body.Mu);
}
