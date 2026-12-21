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
constexpr real64 LD = 384400.0; // Mean lunar distance in km, independent of orbital phase.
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
// Flatten JPL satellite mean elements (ssd.jpl.nasa.gov/sats/elem/) into
// the game plane. As for planets, PeriodDays only sets the starting phase.
constexpr body_orbit
SatelliteOrbit(real64 Axis, real64 E, real64 Peri, real64 Mean, real64 Node, real64 PeriodDays)
{
    return PlanetOrbit(Axis / AU, E, Node + Peri + Mean, Node + Peri, PeriodDays);
}
constexpr body_definition SystemConfig[] = {
    {"SUN", nullptr, 695700.0, 132712440041.27942, 0xFFCE62, {}},
    {"EARTH", "SUN", 6371.0, 398600.435507, 0x2988D8, {AU, 0.01671123}},
    // Planar mean elements. Periapsis angle = -acos(-e) puts the Moon on +X at t=0.
    {"MOON", "EARTH", 1737.4, 4902.800, 0xD4D9E2,
     {LD, LunarEccentricity, 27.32166 * 86400.0, -1.6257239424580654, Pi64 / 2 - LunarEccentricity}},
    // Mean radii and GM: ssd.jpl.nasa.gov/planets/phys_par.html and /astro_par.html.
    {"MARS", "SUN", 3389.5, 42828.375816, 0xF07850,
     PlanetOrbit(1.52371034, 0.09339410, -4.55343205, -23.94362959, 686.98)},
    {"VENUS", "SUN", 6051.8, 324858.592, 0xFFD698,
     PlanetOrbit(0.72333566, 0.00677672, 181.97909950, 131.60246718, 224.701)},
    {"MERCURY", "SUN", 2439.4, 22031.868551, 0xBBAFA5,
     PlanetOrbit(0.38709927, 0.20563593, 252.25032350, 77.45779628, 87.969)},
    // Planet-only GM (ssd.jpl.nasa.gov/sats/phys_par/) keeps future moons separate.
    {"JUPITER", "SUN", 69911.0, 126686531.9, 0xE9B387,
     PlanetOrbit(5.20288700, 0.04838624, 34.39644051, 14.72847983, 4332.59)},
    {"SATURN", "SUN", 58232.0, 37931206.23, 0xEAD18D,
     PlanetOrbit(9.53667594, 0.05386179, 49.95424423, 92.59887831, 10759.22)},
    {"URANUS", "SUN", 25362.0, 5793951.3, 0x82E1E8,
     PlanetOrbit(19.18916464, 0.04725744, 313.23810451, 170.95427630, 30688.5)},
    {"NEPTUNE", "SUN", 24622.0, 6835099.97, 0x527FFF,
     PlanetOrbit(30.06992276, 0.00859048, -55.12002969, 44.96476227, 60182.0)},
    {"PHOBOS", "MARS", 11.08, 0.0007087, 0xD9AB93,
     SatelliteOrbit(9375, 0.015, 216.3, 189.7, 169.2, 0.31897543)},
    {"DEIMOS", "MARS", 6.2, 0.0000962, 0xB7AFA6,
     SatelliteOrbit(23457, 0, 0, 205, 54.3, 1.262435)},
    {"IO", "JUPITER", 1821.49, 5959.91547, 0xFFD564,
     SatelliteOrbit(421800, 0.004, 49.1, 330.9, 0, 1.769907)},
    {"EUROPA", "JUPITER", 1560.80, 3202.71210, 0xACDAF9,
     SatelliteOrbit(671100, 0.009, 45, 345.4, 184, 3.552027)},
    {"GANYMEDE", "JUPITER", 2631.20, 9887.83275, 0xC5B39C,
     SatelliteOrbit(1070400, 0.001, 198.3, 324.8, 58.5, 7.154892)},
    {"CALLISTO", "JUPITER", 2410.30, 7179.28340, 0xA59EB7,
     SatelliteOrbit(1882700, 0.007, 43.8, 87.4, 309.1, 16.690152)},
};
