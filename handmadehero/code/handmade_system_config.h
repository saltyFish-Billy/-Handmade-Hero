#pragma once

#include "handmade_registry.h"

// Append one row per body after its parent. Names are case sensitive.
// Physical fields: radius (km), GM (km^3/s^2), RGB.
// Orbit: semimajor axis (km), eccentricity, period (s), periapsis angle
// and mean anomaly at t=0 (both radians). Period 0 derives it from both GMs.
// Sun first, followed by Earth and Moon. The flight frame keeps Earth at index zero.
// Approximate planar elements, t=0 at Earth's perihelion. Units from JPL:
// https://ssd.jpl.nasa.gov/astro_par.html and https://ssd.jpl.nasa.gov/planets/approx_pos.html
constexpr real64 LunarEccentricity = 0.0549;
constexpr body_definition SystemConfig[] = {
    {"SUN", nullptr, 695700.0, 132712440041.27942, 0xFFCE62, {}},
    {"EARTH", "SUN", 6371.0, 398600.435507, 0x2988D8, {149597870.7, 0.01671123}},
    // Planar mean elements. Periapsis angle = -acos(-e) puts the Moon on +X at t=0.
    {"MOON", "EARTH", 1737.4, 4902.800, 0xD4D9E2,
     {384400.0, LunarEccentricity, 27.32166 * 86400.0, -1.6257239424580654, Pi64 / 2 - LunarEccentricity}},
};
