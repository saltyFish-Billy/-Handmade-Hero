#pragma once

#include "handmade_registry.h"

// Append one row per body after its parent. Names are case sensitive.
// Physical fields: radius (km), GM (km^3/s^2), RGB.
// Orbit: semimajor axis (km), eccentricity, period (s), periapsis angle
// and mean anomaly at t=0 (both radians). Period 0 derives it from both GMs.
// Periods are resolved once at registration. Bodies follow their parent
// orbits analytically. Only spacecraft integrate the combined gravity field.
// Sun first, followed by Earth and Moon. The flight frame keeps Earth at index zero.
// Approximate planar elements, t=0 at Earth's perihelion. Units from JPL:
// https://ssd.jpl.nasa.gov/astro_par.html and https://ssd.jpl.nasa.gov/planets/approx_pos.html
constexpr real64 LunarEccentricity = 0.0549;
constexpr real64 AU = 149597870.7;
// Use JPL's J2000 mean elements in the map plane. Rotate to put Earth's
// perihelion on +X and advance the epoch to that first perihelion.
constexpr body_orbit
PlanetOrbit(real64 AxisAU, real64 E, real64 Longitude, real64 Perihelion, real64 PeriodDays)
{
    constexpr real64 Rad = Pi64 / 180;
    constexpr real64 EarthPeri = 102.93768193;
    real64 Advance = (EarthPeri - 100.46457166) * 365.256 / PeriodDays;
    return {AxisAU * AU, E, 0, (Perihelion - EarthPeri) * Rad, (Longitude - Perihelion + Advance) * Rad};
}
constexpr body_definition SystemConfig[] = {
    {"SUN", nullptr, 695700.0, 132712440041.27942, 0xFFCE62, {}},
    {"EARTH", "SUN", 6371.0, 398600.435507, 0x2988D8, {AU, 0.01671123}},
    // Planar mean elements. Periapsis angle = -acos(-e) puts the Moon on +X at t=0.
    {"MOON", "EARTH", 1737.4, 4902.800, 0xD4D9E2,
     {384400.0, LunarEccentricity, 27.32166 * 86400.0, -1.6257239424580654, Pi64 / 2 - LunarEccentricity}},
    // Mean radii and GM: ssd.jpl.nasa.gov/planets/phys_par.html and /astro_par.html.
    {"MARS", "SUN", 3389.5, 42828.375816, 0xF07850,
     PlanetOrbit(1.52371034, 0.09339410, -4.55343205, -23.94362959, 686.98)},
    {"VENUS", "SUN", 6051.8, 324858.592, 0xFFD698,
     PlanetOrbit(0.72333566, 0.00677672, 181.97909950, 131.60246718, 224.701)},
};
