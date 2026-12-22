#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include "handmade.h"
#include "handmade_math.h"
#include "handmade_orbit.h"
#include "handmade_camera.h"
#include "handmade_render.h"
#include "handmade_font.h"
#include <stdio.h>
#include <string.h>
#if HANDMADE_INTERNAL
#include "handmade_debug.h"
#endif

#include "handmade_system_config.h"

constexpr int BodyCount = ArrayCount(SystemConfig);
// The registry is heliocentric. Flight snapshots put the primary first for
// the existing tide integrator, collision indices and saved camera targets.
constexpr int SunIndex = BodyCount - 1;
constexpr int FlightIndex(int Solar) { return Solar == 0 ? SunIndex : Solar - 1; }
constexpr int SolarIndex(int Flight) { return Flight == SunIndex ? 0 : Flight + 1; }
static_assert(BodyIndexByName(SystemConfig, BodyCount, "SUN") == 0);
constexpr int EarthIndex = FlightIndex(BodyIndexByName(SystemConfig, BodyCount, "EARTH"));
constexpr int MoonIndex = FlightIndex(BodyIndexByName(SystemConfig, BodyCount, "MOON"));
static_assert(EarthIndex == 0 && MoonIndex == 1, "Keep Earth and Moon camera indices stable");
constexpr config_error ConfigError = ValidateBodies(SystemConfig);
static_assert(ConfigError != config_error::Name, "Body names must be unique and nonempty");
static_assert(ConfigError != config_error::Physical, "Check body radius, GM and RGB");
static_assert(ConfigError != config_error::Parent, "Only the root has no parent. List parents before children");
static_assert(ConfigError != config_error::Orbit, "Invalid orbit. Check axis, period, angles and eccentricity");
static_assert(ConfigError != config_error::Surface, "Periapsis intersects the parent body");

using celestial_system = body_snapshot<BodyCount>;
const auto Registry = RegisterBodies(SystemConfig);
const body_orbit &EarthOrbit = Registry.Links[SolarIndex(EarthIndex) - 1].Orbit;
const body_orbit &LunarOrbit = Registry.Links[SolarIndex(MoonIndex) - 1].Orbit;

internal celestial_system
SystemAtTime(real64 Seconds)
{
    celestial_system Solar = Registry.At(Seconds);
    const celestial_body &Origin = Solar.Bodies[SolarIndex(EarthIndex)];
    celestial_system Flight;
    for(int I = 0; I < BodyCount; ++I)
    {
        celestial_body &Body = Flight.Bodies[I];
        Body = Solar.Bodies[SolarIndex(I)];
        Body.Index = I;
        Body.Position = Body.Position - Origin.Position;
        Body.Velocity = Body.Velocity - Origin.Velocity;
    }
    return Flight;
}

const celestial_system EpochSystem = SystemAtTime(0);
const celestial_body &Earth = EpochSystem.Bodies[EarthIndex];
const celestial_body &MoonAtEpoch = EpochSystem.Bodies[MoonIndex];

// The primary defines the map frame and instantaneous two-body orbit readouts.
const celestial_body &PrimaryBody = Earth;
constexpr real64 MinViewHeightKm = 1125.0;
const real64 MaxViewHeightKm = Registry.OverviewHeightKm * 1.7; // Leave room for the instrument panels at 16:9.
constexpr real64 CompactOrbitPixels = 32.0;

enum class integrator
{
    ExplicitEuler,
    SemiImplicitEuler,
    VelocityVerlet,
};
constexpr integrator FlightIntegrator = integrator::VelocityVerlet;
constexpr real64 MaxTurnRate = Pi64 / 4.0; // radians per second
constexpr real64 DryMassKg = 3000.0;
constexpr real64 FuelCapacityKg = 8000.0;
constexpr real64 MaxThrustN = 1600000.0;
constexpr real64 SpecificImpulseSeconds = 5120.0;
constexpr real64 StandardGravityMS2 = 9.80665;
constexpr real64 ExhaustVelocityMS = SpecificImpulseSeconds * StandardGravityMS2;
static_assert(DryMassKg > 0 && FuelCapacityKg >= 0 && MaxThrustN >= 0 && SpecificImpulseSeconds > 0);
constexpr real64 InitialOrbitRadiusKm = 7000.0;
constexpr uint16 DefaultHohmannAltitudeKm = 3629; // Preserves the original 10000 km Earth orbit.
constexpr int KeyboardWarp[] = {5000, 10000, 100000};
constexpr real64 MaxPredictionSeconds = 7.0 * 86400.0; // A lunar transfer takes about five days.

internal spacecraft
MakeInitialShip(const celestial_body &Body, bool Circular = false)
{
    v2 R = {InitialOrbitRadiusKm, 0};
    v2 V = Circular ? CircularVelocity(R, Body.Mu) : v2{0, 7.55};
    // Skip adding zero to preserve the signed zero in existing circular reset snapshots.
    if(Body.Velocity.X != 0 || Body.Velocity.Y != 0) V = V + Body.Velocity;
    return {Body.Position + R, V, 0, 0};
}

internal void
ResetCamera(const celestial_body &Body, camera_state *Camera)
{
    Camera->WorldCenter = Body.Position;
    Camera->ViewHeightKm = 36000.0;
    Camera->Mode = CameraBody;
    Camera->BodyIndex = 0;
}

internal void
FrameCelestialBodies(const celestial_system &System, camera_state *Camera, bool KeyboardOverview, bool StaticMap)
{
    Camera->Mode = CameraFree;
    Camera->BodyIndex = 0;
    if(KeyboardOverview && !StaticMap)
    {
        Camera->WorldCenter = System.Bodies[SunIndex].Position + Registry.OverviewCenter;
        Camera->BodyIndex = SunIndex;
        Camera->ViewHeightKm = Registry.OverviewHeightKm;
        return;
    }
    v2 Low = PrimaryBody.Position, High = Low;
    for(const celestial_body &Body : System.Bodies)
    {
        // Keep the local overview limited to Earth and its satellites.
        if(Body.Index == SunIndex || (Body.Index != EarthIndex &&
           Registry.Links[SolarIndex(Body.Index) - 1].Parent != SolarIndex(EarthIndex))) continue;
        Low.X = fmin(Low.X, Body.Position.X - Body.RadiusKm);
        Low.Y = fmin(Low.Y, Body.Position.Y - Body.RadiusKm);
        High.X = fmax(High.X, Body.Position.X + Body.RadiusKm);
        High.Y = fmax(High.Y, Body.Position.Y + Body.RadiusKm);
    }
    Camera->WorldCenter = (Low + High) * 0.5;
    // Keep a square of map space between the two side panels of the 16:9 view.
    v2 Span = High - Low;
    real64 Height = fmax(Span.X, 1.2 * Span.Y);
    // Leave room for Space to center either end without losing the other one.
    if(KeyboardOverview) Height *= 2;
    Camera->ViewHeightKm = fmax(MinViewHeightKm, fmin(Height, MaxViewHeightKm));
}

internal int
PlanetFor(int Index)
{
    while(Index != SunIndex)
    {
        int Parent = FlightIndex(Registry.Links[SolarIndex(Index) - 1].Parent);
        if(Parent == SunIndex) break;
        Index = Parent;
    }
    return Index;
}

internal void
FramePlanetSystem(const celestial_system &System, camera_state *Camera, int Index)
{
    int Planet = PlanetFor(Index);
    if(Planet == SunIndex)
    {
        FrameCelestialBodies(System, Camera, true, false);
        return;
    }
    int Root = SolarIndex(Planet);
    real64 Extent[BodyCount] = {};
    real64 Radius = System.Bodies[Planet].RadiusKm * 2;
    for(int I = Root + 1; I < BodyCount; ++I)
    {
        const orbit_link &Link = Registry.Links[I - 1];
        if(Link.Parent != Root && Extent[Link.Parent] == 0) continue;
        Extent[I] = Extent[Link.Parent] + Link.Orbit.SemiMajorKm * (1 + Link.Orbit.Eccentricity);
        Radius = fmax(Radius, Extent[I] + Registry.Epoch.Bodies[I].RadiusKm);
    }
    *Camera = {System.Bodies[Planet].Position, 2 * Radius / 0.9, CameraBody, (uint32)Planet};
}

internal void
CycleCameraTarget(const celestial_system &System, camera_state *Camera)
{
    // Use the current view before recentering. Test centers only, independent of disc size or HUD.
    camera_2d View = MakeCamera(Camera->WorldCenter, GameViewWidth, GameViewHeight, Camera->ViewHeightKm);
    uint32 First = Camera->Mode == CameraBody ? Camera->BodyIndex + 1 : 0;
    for(uint32 Index = First; Index < ArrayCount(System.Bodies); ++Index)
    {
        if(InCameraView(View, System.Bodies[Index].Position))
        {
            Camera->Mode = CameraBody;
            Camera->BodyIndex = Index;
            return;
        }
    }

    // The ship closes the cycle and remains reachable from an empty view.
    Camera->Mode = CameraShip;
    Camera->BodyIndex = 0;
}

internal bool
WasPressed(game_button_state Button)
{
    // A quick press and release may both arrive before the next update.
    return Button.HalfTransitionCount >= 2 ||
           (Button.HalfTransitionCount == 1 && Button.EndedDown);
}

internal void
UpdateCamera(const celestial_system &System, camera_state *Camera, const game_input *Input,
             v2 ShipPosition, real64 DeltaTime)
{
    const game_controller_input &Keys = Input->Controllers[0];
    uint8 Version = Input->Maneuver.PlaybackVersion;
    bool LegacyCamera = Version && Version < 6;
    v2 Pan = {};
    if(Keys.IsConnected)
        Pan.X = Keys.ActionRight.EndedDown - Keys.ActionLeft.EndedDown;
    real64 ZoomAxis = 0.0;
    bool SwitchTarget = false;
    const game_controller_input *Overview = nullptr;
    for(const game_controller_input &Controller : Input->Controllers)
    {
        if(!Controller.IsConnected) continue;
        if(WasPressed(Controller.Start))
        {
            ResetCamera(System.Bodies[EarthIndex], Camera);
            return;
        }
        if(WasPressed(Controller.Back)) SwitchTarget = true;
        // Q + E or both bumpers on one controller, including taps between ticks.
        bool Out = Controller.LeftShoulder.EndedDown || WasPressed(Controller.LeftShoulder);
        bool In = Controller.RightShoulder.EndedDown || WasPressed(Controller.RightShoulder);
        if(Out && In && !Overview) Overview = &Controller;
        Pan.X += Controller.StickAverageX;
        Pan.Y += Controller.StickAverageY;
        ZoomAxis += Controller.RightShoulder.EndedDown - Controller.LeftShoulder.EndedDown;
    }

    if(Overview)
    {
        FrameCelestialBodies(System, Camera, Overview == &Keys && !LegacyCamera, Version && Version < 7);
        return;
    }

    // One second on E or four wheel steps halves the visible height.
    if(ZoomAxis != 0.0 || Input->WheelSteps != 0.0f)
    {
        ZoomAxis = fmax(-1.0, fmin(1.0, ZoomAxis));
        real64 ZoomSteps = ZoomAxis * DeltaTime + 0.25 * Input->WheelSteps;
        real64 Height = Camera->ViewHeightKm * exp2(-ZoomSteps);
        Camera->ViewHeightKm = fmax(MinViewHeightKm, fmin(Height, MaxViewHeightKm));
    }

    if(Camera->BodyIndex >= ArrayCount(System.Bodies)) Camera->BodyIndex = 0;
    if(!LegacyCamera && Keys.IsConnected && WasPressed(Keys.Back))
        CycleCameraTarget(System, Camera);
    else if(SwitchTarget)
    {
        // Gamepad Back and pre-V6 replays keep the original ship/primary toggle.
        Camera->Mode = (Camera->Mode == CameraShip) ? CameraBody : CameraShip;
        Camera->BodyIndex = 0;
    }

    // Start free panning from the current target, even when it is moving.
    if(Camera->Mode == CameraBody) Camera->WorldCenter = System.Bodies[Camera->BodyIndex].Position;
    if(Camera->Mode == CameraShip) Camera->WorldCenter = ShipPosition;
    v2 Drag = Input->MouseDrag;
    if(!SwitchTarget && (Pan.X != 0 || Pan.Y != 0 || Drag.X != 0 || Drag.Y != 0))
    {
        Camera->Mode = CameraFree;
        // Cap diagonals without turning a partial stick deflection into full speed.
        if(Dot(Pan, Pan) > 1.0) Pan = NormalizeOrZero(Pan);
        real64 DistanceKm = 0.5 * Camera->ViewHeightKm * DeltaTime;
        Camera->WorldCenter = Camera->WorldCenter + Pan * DistanceKm;
        // Drag is already a displacement. Move the map with the cursor.
        Camera->WorldCenter = Camera->WorldCenter + v2{-Drag.X, Drag.Y} * Camera->ViewHeightKm;
    }
}

internal void
UpdateShipRotation(spacecraft *Ship, const game_input *Input, real64 DeltaTime)
{
    real64 Turn = 0.0;
    for(const game_controller_input &Controller : Input->Controllers)
    {
        if(!Controller.IsConnected) continue;

        Turn += Controller.MoveLeft.EndedDown - Controller.MoveRight.EndedDown;
    }

    // Integrate once per tick, even if several devices are active.
    Turn = fmax(-1.0, fmin(Turn, 1.0));
    Ship->AngularVelocity = Turn * MaxTurnRate;
    Ship->Rotation = remainder(Ship->Rotation + Ship->AngularVelocity * DeltaTime, 2.0 * Pi64);
}

// The local nose is +Y, just like the triangle drawn by ShipVertexToScreen.
internal v2
ShipForward(real64 Rotation)
{
    return Rotate({0, 1}, Rotation);
}

// Signed along the ship's forward axis. Convert N/kg (m/s^2) to km/s^2.
internal real64
EngineAcceleration(real64 MassKg, real64 ThrustN)
{
    if(MassKg <= 0) return 0;
    return ThrustN / MassKg * 0.001;
}

internal real64
FuelRemaining(const game_state *State)
{
    return fmax(0.0, FuelCapacityKg - State->FuelUsedKg);
}

internal real64
FuelFlowKgPerSecond(real64 ThrustN)
{
    return fabs(ThrustN) / ExhaustVelocityMS;
}

// Ideal single-stage delta-v in m/s. log1p preserves precision near an empty tank.
inline real64
RemainingDeltaVMS(real64 FuelKg)
{
    if(FuelKg <= 0) return 0;
    return ExhaustVelocityMS * log1p(FuelKg / DryMassKg);
}

struct engine_burn
{
    real64 Seconds;
    real64 FuelKg;
    real64 AccelKmS2;
};

internal engine_burn
PlanBurn(real64 FuelKg, real64 ThrustN, real64 Seconds)
{
    real64 Flow = FuelFlowKgPerSecond(ThrustN);
    if(FuelKg <= 0 || Flow <= 0 || Seconds <= 0) return {};

    // Use the midpoint mass for the powered part of this physics step.
    real64 Used = fmin(FuelKg, Flow * Seconds);
    real64 Duration = Used == FuelKg ? fmin(Seconds, FuelKg / Flow) : Seconds;
    real64 MidMass = DryMassKg + FuelKg - 0.5 * Used;
    return {Duration, Used, EngineAcceleration(MidMass, ThrustN)};
}

// Live and predicted flight sample every source at both ends of each step.
struct gravity_step
{
    gravity_sources Start, End;
};

internal void
IntegrateFlight(const celestial_body &Body, spacecraft *Ship, real64 Seconds,
                integrator Method, v2 Engine = {}, gravity_step Sources = {})
{
    auto AccelerationAt = [&](v2 Position, gravity_sources Other)
    {
        return GravityAt(Body, Position) + Other.Tide(Body.Position, Position) + Engine;
    };
    v2 Acceleration = AccelerationAt(Ship->Position, Sources.Start);
    switch(Method)
    {
        case integrator::ExplicitEuler:
        {
            Ship->Position = Ship->Position + (Ship->Velocity - Body.Velocity) * Seconds;
            Ship->Velocity = Ship->Velocity + Acceleration * Seconds;
        } break;

        case integrator::SemiImplicitEuler:
        {
            Ship->Velocity = Ship->Velocity + Acceleration * Seconds;
            Ship->Position = Ship->Position + (Ship->Velocity - Body.Velocity) * Seconds;
        } break;

        case integrator::VelocityVerlet:
        {
            real64 HalfStep = 0.5 * Seconds;
            v2 MidVelocity = Ship->Velocity + Acceleration * HalfStep;
            Ship->Position = Ship->Position + (MidVelocity - Body.Velocity) * Seconds;
            Ship->Velocity = MidVelocity + AccelerationAt(Ship->Position, Sources.End) * HalfStep;
        } break;
    }
}

// Return false on contact so a fast-forward update can stop immediately.
internal bool
StepFlight(const celestial_body &Body, spacecraft *Ship, real64 Seconds, v2 Engine = {},
           gravity_step Sources = {}, body_contact *Hit = nullptr)
{
    Assert(Sources.Start.Count == Sources.End.Count);
    v2 Start = Ship->Position;
    IntegrateFlight(Body, Ship, Seconds, FlightIntegrator, Engine, Sources);
    body_contact Contact;
    Contact.Check(0, Start - Body.Position, Ship->Position - Body.Position, Body.RadiusKm);
    for(int I = 0; I < Sources.Start.Count; ++I)
    {
        const celestial_body &A = Sources.Start.Bodies[I], &B = Sources.End.Bodies[I];
        Contact.Check(I + 1, Start - A.Position, Ship->Position - B.Position, A.RadiusKm);
    }
    if(Contact.Index < 0) return true;
    const celestial_body &A = Contact.Index ? Sources.Start.Bodies[Contact.Index - 1] : Body;
    const celestial_body &B = Contact.Index ? Sources.End.Bodies[Contact.Index - 1] : Body;
    Ship->Position = A.Position + (B.Position - A.Position) * Contact.Fraction + Contact.Normal * A.RadiusKm;
    Ship->Velocity = Body.Velocity;
    if(Hit) *Hit = Contact;
    return false;
}

struct flight_epoch
{
    bool SystemGravity;
    real64 Seconds;
};

internal flight_epoch
FlightEpoch(const game_state *State, real64 Offset = 0)
{
    return {!State->LegacyStaticMap, State->SimulationSeconds + Offset};
}

// Display-only ephemeris. Interpolate short spans between exact states using
// both endpoint velocities. Long steps go straight to the analytic solution.
struct map_ephemeris
{
    celestial_system A, B;
    real64 Start = 0, End = 0;

    void Sample(celestial_system &Next, const celestial_system &Current, real64 Time, real64 Dt)
    {
        constexpr real64 Span = 60;
        if(Dt >= Span / 2)
        {
            Next = SystemAtTime(Time);
            End = Start = 0;
            return;
        }
        if(Start == End)
        {
            Start = Time - Dt;
            End = Start + Span;
            A = Current;
            B = SystemAtTime(End);
        }
        else if(Time > End)
        {
            Start = End;
            End += Span;
            A = B;
            B = SystemAtTime(End);
        }
        real64 T = (Time - Start) / Span;
        Next = A;
        for(int I = 1; I < BodyCount; ++I)
        {
            const celestial_body &From = A.Bodies[I], &To = B.Bodies[I];
            v2 D = To.Position - From.Position;
            v2 V = From.Velocity * Span;
            v2 C2 = D * 3 - V * 2 - To.Velocity * Span;
            v2 C3 = V + To.Velocity * Span - D * 2;
            Next.Bodies[I].Position = From.Position + (V + (C2 + C3 * T) * T) * T;
            Next.Bodies[I].Velocity = From.Velocity + (C2 * 2 + C3 * (3 * T)) * (T / Span);
        }
    }
};

// Copying this cursor lets a partial step sample a node without changing the
// trajectory. Reuse the previous endpoint for the next full Verlet step.
struct flight_cursor
{
    flight_epoch Epoch;
    celestial_system System;
    real64 Elapsed = 0;

    explicit flight_cursor(flight_epoch Start) : Epoch(Start), System{}
    {
        if(Epoch.SystemGravity) System = SystemAtTime(Epoch.Seconds);
    }

    bool Advance(const celestial_body &Body, spacecraft *Ship, real64 Dt, v2 Engine = {}, map_ephemeris *Map = nullptr)
    {
        if(!Epoch.SystemGravity) return StepFlight(Body, Ship, Dt, Engine);
        real64 End = Elapsed + Dt;
        celestial_system Next;
        if(Map) Map->Sample(Next, System, Epoch.Seconds + End, Dt);
        else Next = SystemAtTime(Epoch.Seconds + End);
        body_contact Hit;
        if(!StepFlight(Body, Ship, Dt, Engine, {System.Sources(), Next.Sources()}, &Hit))
        {
            Elapsed += Dt * Hit.Fraction;
            System = SystemAtTime(Epoch.Seconds + Elapsed);
            const celestial_body &Surface = System.Bodies[Hit.Index];
            Ship->Position = Surface.Position + Hit.Normal * Surface.RadiusKm;
            return false;
        }
        Elapsed = End;
        System = Next;
        return true;
    }
};

struct orbit_marker
{
    bool Visible;
    v2 Position;
    real64 AltitudeKm;
};

struct flight_prediction
{
    static constexpr int Capacity = 4096;
    v2 Points[Capacity];
    real64 Times[Capacity];
    bool ReachedNode;
    spacecraft AtNode;
    int Count;
    bool Impact;
    orbit_marker Pe, Ap;
    real64 SecondsToPe, SecondsToAp;
    real64 TargetRange, TargetTime, TargetSpeed;
    v2 TargetPosition, TargetOffset, TargetRelativeVelocity;

    real64 Duration() const { return Count ? Times[Count - 1] : 0; }
};

internal real64
PredictionHorizon(orbit_info Orbit)
{
    return Orbit.PeriodSeconds > 0 ? fmin(MaxPredictionSeconds, Orbit.PeriodSeconds) : MaxPredictionSeconds;
}

static_assert(BodyCount <= 255);
constexpr real64 CaptureRangeKm = 15000;

internal real64
BodyRange(int Index)
{
    return fmax(Index == EarthIndex ? 30000.0 : CaptureRangeKm, 3 * EpochSystem.Bodies[Index].RadiusKm);
}

// Preserve the original target codes (1 Moon, 2 Earth) in saved states.
constexpr uint8 TargetCode(int Index)
{
    return (uint8)(Index == 0 ? 2 : Index == 1 ? 1 : Index + 1);
}

constexpr int TargetIndex(uint8 Code)
{
    return Code == 2 ? 0 : Code == 1 ? 1 : Code - 1;
}

internal uint8
NextTarget(uint8 Current, int Origin, int Count)
{
    int Selected = TargetIndex(Current);
    int Next = Selected == Origin ? 0 : Selected + 1;
    if(Next == Origin) ++Next;
    return Next < Count ? TargetCode(Next) : 0;
}

// Conservative local frame boundary at the satellite's closest approach.
internal real64
SatelliteHillKm(int Index)
{
    return Registry.HillKm[SolarIndex(Index)];
}

struct transfer_route
{
    int Origin, Destination;
    real64 AltitudeKm;
    real64 CaptureRange() const { return BodyRange(Destination); }
    real64 TargetRadius() const { return EpochSystem.Bodies[Destination].RadiusKm + AltitudeKm; }
    bool BeyondSatelliteHill() const
    {
        real64 Hill = SatelliteHillKm(Destination);
        return Hill > 0 && TargetRadius() >= Hill;
    }
};

// Map the selected orbits independently of the outermost configured planet.
internal void
FrameSolarTransfer(const celestial_system &System, camera_state *Camera, transfer_route Trip)
{
    auto Apoapsis = [](int Index)
    {
        const body_orbit &O = Registry.Links[SolarIndex(Index) - 1].Orbit;
        return O.SemiMajorKm * (1 + O.Eccentricity);
    };
    real64 End = Trip.Destination == SunIndex ? Trip.TargetRadius() : Apoapsis(Trip.Destination);
    real64 Height = 2.8 * fmax(Apoapsis(Trip.Origin), End);
    *Camera = {System.Bodies[SunIndex].Position, fmin(Height, MaxViewHeightKm), CameraFree, SunIndex};
}

internal bool
TransferSelected(const game_state *State)
{
    return State->Target && TargetIndex(State->Target) < BodyCount;
}

// The selected target stays fixed. Only the departure body advances after capture.
// Parents precede their children, so walking toward the root always terminates.
template<int Count>
internal transfer_route
NextLeg(const body_registry<Count> &System, int Origin, int Goal, real64 FinalAltitude)
{
    int Parent = Origin ? System.Links[Origin - 1].Parent : -1;
    int Next = Parent;
    for(int I = Goal; I > 0 && I != Origin; )
    {
        int P = System.Links[I - 1].Parent;
        if(P == Origin || P == Parent)
        {
            Next = I; // descend to a child or cross directly to a sibling
            break;
        }
        I = P;
    }
    return {Origin, Next, Next == Goal ? FinalAltitude : 500.0};
}

internal bool
IsPlanet(int Index)
{
    return Index != SunIndex && Registry.Links[SolarIndex(Index) - 1].Parent == SolarIndex(SunIndex);
}

internal bool
PlanetTransfer(transfer_route Trip)
{
    return IsPlanet(Trip.Origin) && IsPlanet(Trip.Destination);
}
constexpr uint16 DefaultSolarRadius = 8000;
internal bool
SolarGoal(const game_state *State)
{
    return State->Target == TargetCode(SunIndex);
}

internal real64
FinalAltitudeKm(const game_state *State)
{
    if(SolarGoal(State))
    {
        uint16 Units = State->ArrivalSetting ? State->ArrivalSetting : DefaultSolarRadius;
        return Units * (AU / 10000) - EpochSystem.Bodies[SunIndex].RadiusKm;
    }
    return State->ArrivalSetting ? (real64)State->ArrivalSetting : 500.0;
}

internal transfer_route
Route(const game_state *State)
{
    int Destination = TransferSelected(State) ? TargetIndex(State->Target) : MoonIndex;
    int Origin = State->DepartureIndex < BodyCount ? State->DepartureIndex : EarthIndex;
    if(Origin == Destination) Origin = Destination == EarthIndex ? MoonIndex : EarthIndex;
    transfer_route Leg = NextLeg(Registry, SolarIndex(Origin), SolarIndex(Destination), FinalAltitudeKm(State));
    return {Origin, FlightIndex(Leg.Destination), Leg.AltitudeKm};
}

internal bool
DraftingStop(const game_state *State)
{
    return State->LegCount && !State->Node.Visible() &&
           State->DepartureIndex == TargetIndex(State->Legs[State->LegCount - 1].Target);
}

// The right panel shows the requested endpoints. Route() may insert a parent
// orbit between them, which belongs to the itinerary and the actual burn.
internal transfer_route
RequestedTrip(const game_state *State)
{
    return {State->DepartureIndex, TargetIndex(State->Target), FinalAltitudeKm(State)};
}

internal bool
InCaptureRange(const celestial_system &System, const game_state *State, transfer_route Trip)
{
    if(Trip.BeyondSatelliteHill()) return false;
    v2 Position = State->Ship.Position;
    if(Trip.Destination == SunIndex)
        return Length(Position) > 1500000 &&
               fabs(Length(Position - System.Bodies[SunIndex].Position) - Trip.TargetRadius()) < AU * 0.0005;
    if(Length(Position - System.Bodies[Trip.Destination].Position) >= Trip.CaptureRange()) return false;
    // A close satellite's capture zone can overlap its parent's parking orbit.
    if((State->Node.IsTransfer() && State->Node.Pilot == pilot_mode::Complete) ||
       State->Node.DeltaVMode == delta_v_mode::Capture) return true;
    const celestial_body &Origin = System.Bodies[Trip.Origin];
    orbit_info Orbit = MeasureOrbit(Origin, State->Ship);
    return !Orbit.Bound || Orbit.Eccentricity > 0.02 || Orbit.ApoapsisKm > BodyRange(Trip.Origin);
}

internal int
LocalBody(const celestial_system &System, v2 Position)
{
    // The ship and a small moon share the planet's acceleration. Comparing
    // absolute accelerations alone would select Saturn even at Mimas' surface.
    for(int I = 0; I < SunIndex; ++I)
    {
        v2 R = Position - System.Bodies[I].Position;
        real64 Range = SatelliteHillKm(I);
        if(Range > 0 && Dot(R, R) < Range * Range) return I;
    }
    // Inside Earth's Hill sphere the shared solar acceleration must not
    // steal the automatic frame during a lunar transfer.
    const celestial_body &Sun = System.Bodies[SunIndex];
    real64 Hill = Length(Sun.Position) * cbrt(Earth.Mu / (3 * Sun.Mu));
    return System.DominantBody(Position, Length(Position) < Hill ? SunIndex : -1);
}

internal int
FrameIndex(const game_state *State)
{
    if(State->LegacyStaticMap) return EarthIndex;
    if(State->DisplayFrame && State->DisplayFrame <= BodyCount) return State->DisplayFrame - 1;
    if(TransferSelected(State) && Route(State).Destination == SunIndex) return SunIndex;
    if(TransferSelected(State) && PlanetTransfer(Route(State)) &&
       !InCaptureRange(SystemAtTime(State->SimulationSeconds), State, Route(State))) return SunIndex;
    return LocalBody(SystemAtTime(State->SimulationSeconds), State->Ship.Position);
}

// Only the plotted coordinates follow the selected body. AtNode remains in world space.
internal void
PredictFlight(const celestial_body &Body, flight_prediction *Path, spacecraft Ship,
              real64 NodeSeconds = 0, flight_epoch Epoch = {}, const celestial_body *Anchor = nullptr,
              bool StopAtNode = false, int Destination = MoonIndex, bool Transit = false, bool Scan = false,
              real64 MinApsisTime = 0, bool DisplayOnly = false)
{
    Path->ReachedNode = false;
    Path->Count = 0;
    Path->Impact = false;
    Path->Pe = Path->Ap = {};
    Path->SecondsToPe = Path->SecondsToAp = -1;
    Path->TargetRange = 1.e30;
    Path->TargetTime = Path->TargetSpeed = 0;
    Path->TargetPosition = {};
    if(OnBodySurface(Body, Ship.Position)) return;

    flight_cursor Cursor(Epoch);
    Assert(!Anchor || Epoch.SystemGravity);
    const celestial_body &Reference = Anchor ? Cursor.System.Bodies[Anchor->Index] : Body;
    v2 R = Ship.Position - Reference.Position;
    v2 V = Ship.Velocity - Reference.Velocity;
    orbit_info Orbit = MeasureOrbit(R, V, Reference.Mu);
    // The eccentricity vector points to Pe. Its opposite points to Ap.
    v2 Axis = Orbit.PeriapsisDirection;
    v2 Normal = {-Axis.Y, Axis.X};
    real64 Side = Dot(R, Normal);
    if(fabs(Side) < 1.e-12 * Length(R)) Side = 0;
    bool HasAxis = Orbit.Eccentricity >= CircularEccentricity && R.X * V.Y != R.Y * V.X;
    // Distant Moon views still need the fast Earth orbit's integration steps.
    bool Distant = Anchor && (Length(R) >= BodyRange(Anchor->Index) || Destination == EarthIndex || (Transit && Destination != Anchor->Index));
    orbit_info IntegrationOrbit = Distant ? MeasureOrbit(Body, Ship) : Orbit;
    real64 Remaining = PredictionHorizon(IntegrationOrbit);
    if(Anchor && !Distant && !Orbit.Bound) Remaining = 86400;
    if(Transit || Destination == EarthIndex) Remaining = MaxPredictionSeconds;
    // A pass too close to ignite may put the next usable apsis just beyond one period.
    if(IntegrationOrbit.Bound)
    {
        if(MinApsisTime > 0) Remaining += MinApsisTime + 0.01 * IntegrationOrbit.PeriodSeconds;
        Remaining = fmin(MaxPredictionSeconds, fmax(NodeSeconds, Remaining));
    }
    real64 Horizon = Remaining;
    map_ephemeris Map;
    while(Remaining > 0 && Path->Count < ArrayCount(Path->Points))
    {
        // Short steps near the primary, longer steps on the distant part of the orbit.
        const celestial_body &Primary = Distant ? Body : Reference;
        real64 Radius = Length(Ship.Position - Primary.Position);
        real64 Speed = fmax(Length(Ship.Velocity - Primary.Velocity), sqrt(Primary.Mu / Radius));
        real64 Dt = fmin(Remaining, 0.004 * Radius / Speed);
        if(Epoch.SystemGravity)
            Dt = Cursor.System.Sources().LimitStep(Ship.Position, Ship.Velocity, Dt);
        bool Refine = Epoch.SystemGravity && IntegrationOrbit.Eccentricity > 0.8 && Radius < 60000;
        int Substeps = Refine ? (int)fmin(5.0, ceil(Dt / (200.0 / 120))) : 1;
        if((Transit || Destination == EarthIndex) && Epoch.SystemGravity && Radius >= 40000 &&
           Cursor.System.NearestDistance(Ship.Position) < 12000)
            Substeps = (int)fmax(1.0, ceil(Dt / (200.0 / 120)));
        // Only the phase scan may use larger steps. It cannot arm a burn.
        if(Scan)
        {
            Dt = fmin(Remaining, Dt * 3);
            Substeps = Refine ? 4 : 1;
        }
        // Sample the exact time inside a segment without changing the coast prediction.
        real64 Elapsed = Horizon - Remaining;
        real64 EndTime = Horizon - (Remaining - Dt);
        Path->Times[Path->Count] = EndTime;
        if(NodeSeconds > Elapsed && NodeSeconds <= EndTime)
        {
            Path->AtNode = Ship;
            flight_cursor Sample = Cursor;
            real64 Left = NodeSeconds - Elapsed;
            for(int J = 0; J < Substeps && Left > 0; ++J)
            {
                real64 Step = fmin(Left, Dt / Substeps);
                Path->ReachedNode = Sample.Advance(Body, &Path->AtNode, Step);
                if(!Path->ReachedNode) break;
                Left -= Step;
            }
            if(StopAtNode) return;
        }
        spacecraft Previous = Ship;
        real64 Radial = Dot(R, Ship.Velocity - Reference.Velocity);
        // Small launch errors amplify over several days. Refine the fast part
        // of a transfer without increasing the polyline's memory footprint.
        bool Flying = true;
        for(int J = 0; J < Substeps && Flying; ++J)
            Flying = Cursor.Advance(Body, &Ship, Dt / Substeps, {}, DisplayOnly ? &Map : nullptr);
        if(!Flying && Epoch.SystemGravity)
        {
            EndTime = Cursor.Elapsed;
            Path->Times[Path->Count] = EndTime;
        }
        if(Epoch.SystemGravity)
        {
            const celestial_body &Target = Cursor.System.Bodies[Destination];
            real64 Range = Length(Ship.Position - Target.Position);
            if(Range < Path->TargetRange)
            {
                Path->TargetRange = Range;
                Path->TargetTime = EndTime;
                Path->TargetPosition = Target.Position;
                Path->TargetOffset = Ship.Position - Target.Position;
                Path->TargetRelativeVelocity = Ship.Velocity - Target.Velocity;
                Path->TargetSpeed = Length(Path->TargetRelativeVelocity);
            }
        }
        R = Ship.Position - Reference.Position;
        Path->Points[Path->Count++] = Anchor ? Anchor->Position + R : Ship.Position;
        Remaining -= Dt;
        // Only label crossings reached by this prediction, in either direction.
        real64 NextSide = Dot(R, Normal);
        if(Epoch.SystemGravity && HasAxis && Flying)
        {
            // A moving perturber can rotate the apsides away from the initial axis.
            real64 Next = Dot(R, Ship.Velocity - Reference.Velocity);
            bool Pe = Radial <= 0 && Next > 0;
            bool Ap = Radial >= 0 && Next < 0;
            orbit_marker &Marker = Pe ? Path->Pe : Path->Ap;
            if((Pe || Ap) && !Marker.Visible)
            {
                real64 Partial = Dt * Radial / (Radial - Next);
                if(Elapsed + Partial < MinApsisTime) continue;
                flight_cursor Sample({true, Epoch.Seconds + Elapsed});
                Sample.Advance(Body, &Previous, Partial);
                v2 Offset = Previous.Position - (Anchor ? Sample.System.Bodies[Anchor->Index].Position : Body.Position);
                Marker = {true, Anchor ? Anchor->Position + Offset : Previous.Position, Length(Offset) - Reference.RadiusKm};
                (Pe ? Path->SecondsToPe : Path->SecondsToAp) = Elapsed + Partial;
            }
        }
        else if(!Epoch.SystemGravity && HasAxis && Side * NextSide <= 0)
        {
            // Interpolate the axis crossing inside the prediction step.
            real64 Fraction = Side != NextSide ? Side / (Side - NextSide) : 0.0;
            real64 Crossing = fmax(0.0, Horizon - Remaining - Dt * (1.0 - Fraction));
            if(Crossing >= MinApsisTime && Dot(R, Axis) > 0 && Orbit.PeriapsisKm > Body.RadiusKm && !Path->Pe.Visible)
            {
                Path->Pe = {true, Body.Position + Axis * Orbit.PeriapsisKm,
                            Orbit.PeriapsisKm - Body.RadiusKm};
                Path->SecondsToPe = Crossing;
            }
            if(Crossing >= MinApsisTime && Dot(R, Axis) < 0 && Orbit.ApoapsisKm > Body.RadiusKm && !Path->Ap.Visible)
            {
                Path->Ap = {true, Body.Position - Axis * Orbit.ApoapsisKm,
                            Orbit.ApoapsisKm - Body.RadiusKm};
                Path->SecondsToAp = Crossing;
            }
        }
        if((Transit || Destination == EarthIndex) && Flying && Path->TargetRange < BodyRange(Destination) &&
           EndTime > Path->TargetTime + 600) break;
        Side = NextSide;
        if(!Flying || OnBodySurface(Body, Ship.Position))
        {
            Path->Impact = true;
            break;
        }
    }
}

constexpr real64 OrbitMarkerRadius = 10.0;

// Pick the closest point on the polyline, including the gaps between cyan dashes.
internal real64
PickManeuverTime(const celestial_body &Body, const game_state *State, const maneuver_input &Input)
{
    const camera_state &View = State->Camera;
    camera_2d Camera = MakeCamera(View.WorldCenter, Input.Width, Input.Height, View.ViewHeightKm);
    flight_prediction Path;
    int Frame = FrameIndex(State);
    celestial_body Focus = SystemAtTime(State->SimulationSeconds).Bodies[Frame];
    PredictFlight(Body, &Path, State->Ship, 0, FlightEpoch(State), Frame ? &Focus : nullptr);
    // A single pixel can represent several seconds at low zoom. Clicking inside
    // an apsis marker selects the interpolated crossing instead of a rounded pixel.
    if(Path.SecondsToAp > 0 &&
       Length(Input.Click - WorldToScreen(Camera, Path.Ap.Position)) <= OrbitMarkerRadius)
        return Path.SecondsToAp;
    if(Path.SecondsToPe > 0 &&
       Length(Input.Click - WorldToScreen(Camera, Path.Pe.Position)) <= OrbitMarkerRadius)
        return Path.SecondsToPe;
    v2 A = WorldToScreen(Camera, State->Ship.Position);
    real64 BestSq = 24.0 * 24.0;
    real64 Seconds = 0, PreviousTime = 0;
    for(int I = 0; I < Path.Count; ++I)
    {
        v2 B = WorldToScreen(Camera, Path.Points[I]);
        v2 AB = B - A;
        real64 LengthSq = Dot(AB, AB);
        real64 T = LengthSq > 0 ? Dot(Input.Click - A, AB) / LengthSq : 0;
        T = fmin(1.0, fmax(0.0, T));
        v2 Offset = Input.Click - (A + AB * T);
        real64 DistanceSq = Dot(Offset, Offset);
        if(DistanceSq < BestSq)
        {
            BestSq = DistanceSq;
            Seconds = fmax(1.0, PreviousTime + T * (Path.Times[I] - PreviousTime));
        }
        A = B;
        PreviousTime = Path.Times[I];
    }
    return Seconds;
}

internal real64
HohmannAltitude(const game_state *State)
{
    return !TransferSelected(State) && State->ArrivalSetting ?
           State->ArrivalSetting : DefaultHohmannAltitudeKm;
}

internal real64
HohmannDepartureTime(const celestial_body &Body, const game_state *State)
{
    orbit_info Orbit = MeasureOrbit(Body, State->Ship);
    if(!Orbit.Bound || Orbit.PeriapsisKm <= 0) return 0;
    real64 Target = Body.RadiusKm + HohmannAltitude(State);
    real64 Hill = SatelliteHillKm(Body.Index);
    if(Hill > 0 && Target >= Hill) return 0;
    real64 Radius = Length(State->Ship.Position - Body.Position);
    bool Circular = Orbit.Eccentricity < CircularEccentricity;
    bool FromPe = Target > Radius;
    // If the requested circle touches the current orbit, circularize at that contact.
    if(fabs(Target - Orbit.PeriapsisKm) <= 1) FromPe = true;
    else if(fabs(Target - Orbit.ApoapsisKm) <= 1) FromPe = false;
    real64 Start = Circular ? Radius : (FromPe ? Orbit.PeriapsisKm : Orbit.ApoapsisKm);
    real64 Speed = sqrt(2 * Body.Mu * (1 / Start - 1 / (Orbit.PeriapsisKm + Orbit.ApoapsisKm)));
    real64 Desired = sqrt(2 * Body.Mu / Start * Target / (Start + Target));
    real64 Fuel = FuelForDeltaV(DryMassKg + FuelRemaining(State), 1000 * (Desired - Speed), ExhaustVelocityMS);
    real64 Flow = FuelFlowKgPerSecond(MaxThrustN);
    // Allow time to confirm, turn through 180 degrees and center the burn on the apsis.
    real64 Lead = 5 + Pi64 / MaxTurnRate + (Flow > 0 ? 0.5 * Fuel / Flow : 0);
    if(Circular) return Lead;
    flight_prediction Path;
    PredictFlight(Earth, &Path, State->Ship, 0, FlightEpoch(State), Body.Index ? &Body : nullptr,
                  false, MoonIndex, false, false, Lead);
    return FromPe ? Path.SecondsToPe : Path.SecondsToAp;
}

internal void
UpdateNodeDeltaV(const celestial_body &Primary, maneuver_node *Node, const flight_prediction &Path, flight_epoch Epoch)
{
    if(Node->DeltaVMode == delta_v_mode::Manual || Node->IsTransfer() || Node->DeltaVMode == delta_v_mode::Arrival ||
       Node->DeltaVMode == delta_v_mode::Capture) return;
    celestial_body Body = Node->ReferenceIndex && Epoch.SystemGravity ?
        SystemAtTime(Epoch.Seconds + Node->Seconds).Bodies[Node->ReferenceIndex] : Primary;
    Node->DeltaVMS = 0;
    Node->DeltaVMode = Path.ReachedNode ?
        SolveNodeDeltaV(Path.AtNode.Position - Body.Position, Path.AtNode.Velocity - Body.Velocity,
                        Body.RadiusKm + (Node->TargetAltitudeKm ? Node->TargetAltitudeKm : DefaultHohmannAltitudeKm),
                        Body.Mu, &Node->DeltaVMS) :
        delta_v_mode::Unavailable;
    // Do not arm a burn displayed as 0.00 m/s.
    if(fabs(Node->DeltaVMS) < 0.005) Node->DeltaVMS = 0;
}

struct transfer_progress
{
    std::atomic<bool> Cancel = false;
    std::atomic<int> Window = 0;
    std::atomic<int> Leg = 0;
};

struct planned_leg
{
    transfer_route Trip;
    real64 DeltaVMS, Seconds;
};

struct flight_plan
{
    planned_leg Legs[ArrayCount(game_state{}.Legs)];
    int Count, Solved;
    real64 StartSeconds;
};

// Preview only. No worker ever writes to the live plan or arms a later leg.
global_variable flight_plan DisplayPlan;
internal maneuver_node PlanJourney(const game_state *State, flight_plan *Plan, transfer_progress *Progress = nullptr);
internal maneuver_node PlanCapture(const game_state *State);

internal void
EditManeuver(const celestial_body &Body, maneuver_node *Node, const game_state *State,
             const maneuver_input &Input)
{
    if(Input.Toggle)
    {
        bool Arrived = Node->IsTransfer() && Node->Pilot == pilot_mode::Complete;
        if(Node->DeltaVMode == delta_v_mode::Correction && !Node->Held && !Node->Automatic())
        {
            // Decline the optional burn and continue on the original coast.
            Node->ArrivalSeconds += (real32)Node->Seconds;
            Node->Seconds = 0;
            Node->DeltaVMode = delta_v_mode::Transfer;
            Node->Held = Node->Cruising = Node->CheckedMidcourse = true;
            Node->Pilot = pilot_mode::Complete;
            return;
        }
        if(Input.Toggle == ToggleHohmann && Node->DeltaVMode == delta_v_mode::TargetRadius && Node->Pilot == pilot_mode::Complete &&
           Node->ArrivalSeconds + Node->Seconds > 0)
        {
            real64 Wait = Node->ArrivalSeconds + Node->Seconds;
            flight_prediction Arrival;
            uint8 Index = Node->ReferenceIndex;
            celestial_body Focus = SystemAtTime(State->SimulationSeconds).Bodies[Index];
            PredictFlight(Body, &Arrival, State->Ship, Wait, FlightEpoch(State), Index ? &Focus : nullptr, true);
            if(Arrival.ReachedNode)
            {
                Focus = SystemAtTime(State->SimulationSeconds + Wait).Bodies[Index];
                orbit_info Orbit = MeasureOrbit(Focus, Arrival.AtNode);
                *Node = {Wait, 1000 * (Orbit.CircularSpeed - Length(Arrival.AtNode.Velocity - Focus.Velocity))};
                Node->ReferenceIndex = Index;
                Node->DeltaVMode = delta_v_mode::Arrival;
                return;
            }
        }
        transfer_route Trip = Route(State);
        if((!Node->Visible() || Arrived) && TransferSelected(State) &&
           InCaptureRange(SystemAtTime(State->SimulationSeconds), State, Trip))
        {
            *Node = PlanCapture(State);
            return;
        }
        if(Node->Visible()) *Node = {};
        else if(TransferSelected(State))
        {
            *Node = PlanJourney(State, &DisplayPlan);
            return;
        }
        else
        {
            bool AutoOrbit = Input.Toggle == ToggleHohmann && !Input.PlaybackVersion;
            if(!AutoOrbit && !Input.PlaybackVersion && !Input.LegacyDeltaV) return;
            celestial_system System = SystemAtTime(State->SimulationSeconds);
            int Local = State->LegacyStaticMap ? EarthIndex : LocalBody(System, State->Ship.Position);
            real64 Time = AutoOrbit ? HohmannDepartureTime(System.Bodies[Local], State) : 600;
            *Node = {Time, Input.LegacyDeltaV ? 100.0 : 0.0};
            if(!Input.LegacyDeltaV) Node->ReferenceIndex = (uint8)Local;
            if(Time <= 0)
            {
                Node->DeltaVMode = delta_v_mode::Unavailable;
                Node->Held = true;
                Node->Pilot = pilot_mode::Blocked;
                return;
            }
            if(Local && !AutoOrbit && !Input.LegacyDeltaV) Node->DeltaVMS = 100;
            else if(!Input.LegacyDeltaV) Node->DeltaVMode = delta_v_mode::TargetRadius;
        }
    }
    delta_v_mode Mode = Node->DeltaVMode;
    if(Node->IsTransfer() || Mode == delta_v_mode::Capture || Mode == delta_v_mode::Arrival) Mode = delta_v_mode::Manual;
    if(Input.Width > 0 && Input.Height > 0)
    {
        real64 Time = PickManeuverTime(Body, State, Input);
        if(Time > 0)
        {
            *Node = {Time, Node->Visible() ? Node->DeltaVMS : 100.0};
            Node->ReferenceIndex = (uint8)FrameIndex(State);
        }
    }
    if(Node->Seconds > 0 && (Input.MoveSeconds || Input.ChangeMS))
    {
        uint8 NodeFrame = Node->ReferenceIndex;
        orbit_info Current = MeasureOrbit(NodeFrame ? SystemAtTime(State->SimulationSeconds).Bodies[NodeFrame] : Body, State->Ship);
        *Node = {fmin(PredictionHorizon(Current), fmax(1.0, Node->Seconds + Input.MoveSeconds)),
                 Node->DeltaVMS};
        Node->ReferenceIndex = NodeFrame;
    }
    if(Node->Seconds > 0 && !Node->Held)
    {
        if(Mode != delta_v_mode::Manual)
        {
            flight_prediction Path;
            celestial_body Focus = SystemAtTime(State->SimulationSeconds).Bodies[Node->ReferenceIndex];
            PredictFlight(Body, &Path, State->Ship, Node->Seconds, FlightEpoch(State), Node->ReferenceIndex ? &Focus : nullptr, true);
            Node->TargetAltitudeKm = (uint16)HohmannAltitude(State);
            Node->DeltaVMode = Mode;
            UpdateNodeDeltaV(Body, Node, Path, FlightEpoch(State));
        }
        // I/K takes ownership of the value. Later time edits keep the manual setting.
        if(Input.ChangeMS)
        {
            Node->DeltaVMode = delta_v_mode::Manual;
            Node->DeltaVMS = fmin(10000.0, fmax(-10000.0, Node->DeltaVMS + Input.ChangeMS));
        }
    }
}

internal maneuver_preview
PreviewManeuver(const celestial_body &Body, const flight_prediction &Path, real64 DeltaVMS, real64 FuelKg)
{
    maneuver_preview Plan = {};
    if(!Path.ReachedNode) return Plan;
    v2 Velocity = Path.AtNode.Velocity - Body.Velocity;
    if(Length(Velocity) == 0) return Plan;
    Plan.Valid = true;
    Plan.After = Path.AtNode;
    v2 Prograde = NormalizeOrZero(Velocity);
    Plan.Direction = Prograde * (DeltaVMS < 0 ? -1.0 : 1.0);
    Plan.After.Velocity = Plan.After.Velocity + Prograde * (DeltaVMS * 0.001);
    Plan.Orbit = MeasureOrbit(Body, Plan.After);
    Plan.Impact = Plan.Orbit.Bound && Plan.Orbit.PeriapsisKm <= Body.RadiusKm;

    // Ideal impulse for the orbit, finite full-thrust estimate for manual timing.
    Plan.FuelKg = FuelForDeltaV(DryMassKg + FuelKg, DeltaVMS, ExhaustVelocityMS);
    real64 Flow = FuelFlowKgPerSecond(MaxThrustN);
    if(Flow > 0) Plan.BurnSeconds = Plan.FuelKg / Flow;
    Plan.Feasible = DeltaVMS == 0 || (Flow > 0 && Plan.FuelKg <= FuelKg);
    return Plan;
}

#include "handmade_transfer.h"

// Expand required parent-orbit transfers in a temporary plan. Never install
// a truncated itinerary or change the running maneuver while editing.
internal int
BuildStops(int Origin, route_request Request, confirmed_leg *Result)
{
    game_state Draft = {};
    Draft.DepartureIndex = (uint8)Origin;
    for(uint8 Code : Request.Stops)
    {
        if(!Code) break;
        int Goal = TargetIndex(Code);
        if(Goal >= BodyCount || Goal == SunIndex || Goal == Draft.DepartureIndex) return 0;
        Draft.Target = Code;
        int Before = Draft.LegCount;
        AppendDestination(&Draft);
        if(Draft.LegCount == Before || Draft.DepartureIndex != Goal) return 0;
    }
    if(Result) memcpy(Result, Draft.Legs, sizeof(Draft.Legs));
    return Draft.LegCount;
}

// The main thread owns the live ship. The worker only reads its own snapshot.
// A replacement request can overwrite the queue while an old trial winds down.
struct transfer_worker
{
    std::thread Thread;
    std::mutex Lock;
    std::condition_variable Wake;
    transfer_progress Progress;
    game_state Snapshot = {};
    maneuver_node Result = {};
    flight_plan Itinerary = {};
    bool Stop = false, Queued = false, Ready = false;
    bool Pending = false, Confirmed = false; // main thread only

    void Run()
    {
        std::unique_lock Guard(Lock);
        for(;;)
        {
            Wake.wait(Guard, [&] { return Stop || Queued; });
            if(Stop) return;
            game_state Copy = Snapshot;
            Queued = false;
            Progress.Cancel.store(false);
            Guard.unlock();
            flight_plan Journey;
            maneuver_node Plan = PlanJourney(&Copy, &Journey, &Progress);
            Guard.lock();
            if(!Progress.Cancel.load())
            {
                Result = Plan;
                Itinerary = Journey;
                Ready = true;
            }
        }
    }

    void Start(const game_state &State, bool Execute)
    {
        std::lock_guard Guard(Lock);
        Confirmed = Execute;
        Snapshot = State;
        Progress.Window.store(0);
        Progress.Leg.store(0);
        Ready = false;
        Pending = Queued = true;
        Wake.notify_one();
    }

    void Cancel()
    {
        if(!Pending) return;
        std::lock_guard Guard(Lock);
        Progress.Cancel.store(true);
        Confirmed = Pending = Queued = Ready = false;
    }

    void Poll(game_state *State, maneuver_input *Controls)
    {
        Confirmed |= Controls->Execute;
        Controls->Execute = false;
        std::lock_guard Guard(Lock);
        if(!Ready) return;
        Pending = Ready = false;
        real64 Elapsed = State->SimulationSeconds - Snapshot.SimulationSeconds;
        if(Elapsed < 0 || State->Target != Snapshot.Target ||
           State->DepartureIndex != Snapshot.DepartureIndex ||
           State->ArrivalSetting != Snapshot.ArrivalSetting ||
           State->FuelUsedKg != Snapshot.FuelUsedKg || State->Node.Visible()) return;
        if(!Result.Held)
        {
            Result.Seconds -= Elapsed;
            if(Result.Seconds <= Result.Original.BurnSeconds * 0.5 + Pi64 / MaxTurnRate) return;
        }
        State->Node = Result;
        DisplayPlan = Itinerary;
        Controls->Execute = Confirmed && !Result.Held;
    }
};

global_variable transfer_worker Planner;

extern "C" __declspec(dllexport) void
GameSetBackgroundPlanning(bool32 Enabled)
{
    // An older host never opts in, so it can still unload this DLL safely.
    if(Enabled && !Planner.Thread.joinable())
    {
        Planner.Stop = false;
        try { Planner.Thread = std::thread([] { Planner.Run(); }); }
        catch(const std::system_error &) { /* Keep synchronous planning available. */ }
    }
    else if(!Enabled && Planner.Thread.joinable())
    {
        Planner.Cancel();
        {
            std::lock_guard Guard(Planner.Lock);
            Planner.Stop = true;
        }
        Planner.Wake.notify_one();
        Planner.Thread.join();
    }
}

internal maneuver_preview
PreviewNode(const celestial_body &Body, const flight_prediction &Path, const maneuver_node &Node,
            real64 FuelKg, flight_epoch Epoch)
{
    celestial_body Reference = Node.ReferenceIndex && Epoch.SystemGravity ?
        SystemAtTime(Epoch.Seconds + Node.Seconds).Bodies[Node.ReferenceIndex] : Body;
    return PreviewManeuver(Reference, Path, Node.DeltaVMS, FuelKg);
}

internal void
AdvanceManeuver(const celestial_body &Body, maneuver_node *Node, const spacecraft &Ship, real64 FuelKg,
                real64 ElapsedSeconds, real64 PoweredSeconds, flight_epoch Epoch = {})
{
    if(!Node->Visible()) return;

    // Snapshot before any thrust changes the orbit, or before warp crosses
    // the node in a single tick. The node is the burn midpoint, not the cutoff.
    if(!Node->Held && (PoweredSeconds > 0 || Node->Seconds <= ElapsedSeconds))
    {
        flight_prediction Path;
        celestial_body Focus = SystemAtTime(Epoch.Seconds).Bodies[Node->ReferenceIndex];
        PredictFlight(Body, &Path, Ship, Node->Seconds, Epoch, Node->ReferenceIndex && Epoch.SystemGravity ? &Focus : nullptr);
        UpdateNodeDeltaV(Body, Node, Path, Epoch);
        if(Node->DeltaVMode != delta_v_mode::Capture)
            Node->Original = PreviewNode(Body, Path, *Node, FuelKg, Epoch);
        Node->Held = true;
    }
    Node->Seconds -= ElapsedSeconds;
    if(Node->Pilot != pilot_mode::Complete)
        Node->FiredSeconds += PoweredSeconds;
}

internal real64
TurnToHeading(const spacecraft &Ship, v2 Direction)
{
    return remainder(atan2(-Direction.X, Direction.Y) - Ship.Rotation, 2.0 * Pi64);
}

internal bool RefinePlanetDeparture(game_state *State, maneuver_preview *Plan);

internal void
ArmManeuver(const celestial_body &Body, game_state *State)
{
    maneuver_node &Node = State->Node;
    if(!Node.Visible() || Node.Held) return;
    flight_prediction Path;
    celestial_body Focus = SystemAtTime(State->SimulationSeconds).Bodies[Node.ReferenceIndex];
    PredictFlight(Body, &Path, State->Ship, Node.Seconds, FlightEpoch(State), Node.ReferenceIndex ? &Focus : nullptr);
    UpdateNodeDeltaV(Body, &Node, Path, FlightEpoch(State));
    maneuver_preview Plan = PreviewNode(Body, Path, Node, FuelRemaining(State), FlightEpoch(State));
    if(Node.DeltaVMode == delta_v_mode::Capture)
    {
        Node = PlanCapture(State);
        if(Node.Held) return;
        Plan = Node.Original;
    }
    if(Node.IsTransfer())
    {
        if(Node.DeltaVMode == delta_v_mode::Correction) Plan = Node.Original;
        else
        {
            parking_coast Parking;
            Parking.Begin(State, Node.Seconds);
            Path.ReachedNode = Parking.Sample(Node.Seconds, &Path.AtNode);
            Plan = TransferBurn(State, Path, Node.DeltaVMS, Node.Seconds, Parking);
        }
        if(Plan.Valid && Plan.Feasible && PlanetTransfer(Route(State)))
        {
            if(!RefinePlanetDeparture(State, &Plan))
            {
                Node.Pilot = pilot_mode::Blocked;
                return;
            }
        }
        else if(Plan.Valid && Plan.Feasible && Route(State).Destination == SunIndex)
        {
            real64 Half = Plan.BurnSeconds * 0.5;
            solar_pass Pass = SolarPass(Plan.After, FlightEpoch(State, Node.Seconds + Half), Route(State).TargetRadius());
            if(!SolarBudget(Pass, FuelRemaining(State) - Plan.FuelKg))
            {
                Node.Pilot = pilot_mode::Blocked;
                return;
            }
            Node.ArrivalSeconds = (real32)(Half + Pass.Seconds);
        }
        else if(Plan.Valid && Plan.Feasible)
        {
            real64 Half = 0.5 * Plan.BurnSeconds;
            PredictFlight(Body, &Path, Plan.After, 0, FlightEpoch(State, Node.Seconds + Half),
                          nullptr, false, Route(State).Destination, true);
            if(!ArrivalFeasible(Path, Route(State), FuelRemaining(State) - Plan.FuelKg))
            {
                Node.Pilot = pilot_mode::Blocked;
                return;
            }
            if(Node.DeltaVMode == delta_v_mode::Transfer) Node.ArrivalSeconds = (real32)(Half + Path.TargetTime);
        }
    }
    // Check both burns before committing to a change of circular orbit.
    if(Node.DeltaVMode == delta_v_mode::TargetRadius && Plan.Valid && Plan.Orbit.Bound)
    {
        Focus = SystemAtTime(State->SimulationSeconds + Node.Seconds).Bodies[Node.ReferenceIndex];
        bool ToAp = Focus.RadiusKm + Node.TargetAltitudeKm > Length(Plan.After.Position - Focus.Position);
        real64 Radius = ToAp ? Plan.Orbit.ApoapsisKm : Plan.Orbit.PeriapsisKm;
        if(Radius > Focus.RadiusKm)
        {
            v2 R = Plan.After.Position - Focus.Position, V = Plan.After.Velocity - Focus.Velocity;
            real64 Speed = fabs(R.X * V.Y - R.Y * V.X) / Radius;
            real64 SecondDV = 1000 * fabs(sqrt(Focus.Mu / Radius) - Speed);
            if(SecondDV > RemainingDeltaVMS(FuelRemaining(State) - Plan.FuelKg))
            {
                Node.Pilot = pilot_mode::Blocked;
                return;
            }
        }
    }
    bool UnsafeOrbit = Node.DeltaVMode != delta_v_mode::Manual && Plan.Impact;
    if(!Plan.Valid || !Plan.Feasible || Node.DeltaVMS == 0 || UnsafeOrbit)
    {
        Node.Pilot = pilot_mode::Blocked;
        return;
    }
    real64 Start = Node.Seconds - 0.5 * Plan.BurnSeconds;
    if(Start < 0 || fabs(TurnToHeading(State->Ship, Plan.Direction)) > MaxTurnRate * Start)
    {
        Node.Pilot = pilot_mode::TooLate;
        return;
    }
    Node.Original = Plan;
    Node.Held = true;
    Node.Pilot = pilot_mode::Turning;
}

// Both pilots use the same engine. Delay and Duration allow ignition and cutoff
// between fixed updates, without rounding the burn to a whole number of ticks.
struct flight_command
{
    int Scale;
    real64 ThrustN, Delay, Duration;
};

internal flight_command
PilotCommand(game_state *State, int RequestedScale, real64 Dt)
{
    maneuver_node &Node = State->Node;
    spacecraft &Ship = State->Ship;
    const maneuver_preview &Plan = Node.Original;
    real64 Error = TurnToHeading(Ship, Plan.Direction);
    real64 Turn = fmax(-MaxTurnRate * Dt, fmin(Error, MaxTurnRate * Dt));
    Ship.AngularVelocity = Turn / Dt;
    Ship.Rotation = remainder(Ship.Rotation + Turn, 2.0 * Pi64);

    real64 Start = Node.Seconds - 0.5 * Plan.BurnSeconds;
    if(Start >= Dt)
    {
        Node.Pilot = fabs(Error - Turn) > 1.e-10 ? pilot_mode::Turning : pilot_mode::Waiting;
        // Reserve the remaining turn time plus two seconds at 1x. Even a
        // maximum-warp tick must not skip past ignition.
        real64 AlignSeconds = fabs(Error - Turn) / fmax(MaxTurnRate, 1.e-12);
        real64 SafeScale = floor((Start - AlignSeconds - 2.0) / Dt);
        int Scale = (int)fmax(1.0, fmin(SafeScale, (real64)RequestedScale));
        return {Scale, 0, 0, 0};
    }
    if(fabs(Error - Turn) > 1.e-8)
    {
        Node.Pilot = pilot_mode::TooLate;
        Node.Held = false;
        return {1, 0, 0, 0};
    }
    Node.Pilot = pilot_mode::Burning;
    real64 Delay = fmax(Start, 0.0);
    real64 Left = fmax(0.0, Plan.BurnSeconds - Node.FiredSeconds);
    return {1, MaxThrustN, Delay, fmin(Dt - Delay, Left)};
}

internal void
FinishManeuver(const celestial_body &Body, game_state *State)
{
    maneuver_node &Node = State->Node;
    const orbit_info &Target = Node.Original.Orbit;
    orbit_info Actual = MeasureOrbit(Body, State->Ship);
    Node.PeErrorKm = Actual.PeriapsisKm - Target.PeriapsisKm;
    Node.HasApError = Actual.ApoapsisKm > 0 && Target.ApoapsisKm > 0;
    if(Node.HasApError) Node.ApErrorKm = Actual.ApoapsisKm - Target.ApoapsisKm;
    Node.Pilot = pilot_mode::Complete;
}

internal void
SampleTrail(flight_trail *Trail, v2 Position)
{
    constexpr int Capacity = ArrayCount(Trail->Points);
    int Last = (Trail->Next + Capacity - 1) % Capacity;
    if(Trail->Count && Length(Position - Trail->Points[Last]) < 50.0) return;
    Trail->Points[Trail->Next] = Position;
    Trail->Next = (Trail->Next + 1) % Capacity;
    if(Trail->Count < Capacity) ++Trail->Count;
}

internal int
FlightTimeScale(const game_input *Input)
{
    // Ignore invalid bits from the padding of older input snapshots.
    uint32 Keys = Input->WarpKeys <= 7 ? Input->WarpKeys : 0;
    int Scale = (Keys & 4) ? KeyboardWarp[2] : (Keys & 2) ? KeyboardWarp[1] : (Keys & 1) ? KeyboardWarp[0] : 1;
    for(int I = 0; I < ArrayCount(Input->Controllers); ++I)
    {
        const game_controller_input &Pad = Input->Controllers[I];
        if(!Pad.IsConnected) continue;
        bool Fast = (I == 0 ? Pad.MoveUp : Pad.ActionUp).EndedDown != 0;
        bool Boost = I != 0 && Pad.ActionRight.EndedDown;
        int Requested = Boost ? (Fast ? 10000 : 1000) : (Fast ? 200 : 1);
        if(Requested > Scale) Scale = Requested;
    }
    return Scale;
}

internal void CycleVisibleFrame(game_state *State, bool Cockpit);

internal void
UpdateFlight(const celestial_body &Body, game_state *State, const game_input *Input,
             real64 DeltaTime, game_memory *Memory, bool SimulateBurn = false)
{
    spacecraft *Ship = &State->Ship;
    flight_trail *Trail = &State->Trail;
#if HANDMADE_INTERNAL
    debug_conservation *Stats = DebugConservationStorage(Memory);
    if(Stats) DebugBeginCoast(Stats, *Ship, Body);
#endif
    bool ForwardThrust = false;
    bool ReverseThrust = false;
    bool Manual = false;
    for(int Index = 0; Index < ArrayCount(Input->Controllers); ++Index)
    {
        const game_controller_input &Controller = Input->Controllers[Index];
        if(!Controller.IsConnected) continue;
        // Keyboard: W/S for thrust, Z for reset. Pad: D-pad and Y/A.
        bool Keyboard = (Index == 0);
        game_button_state Forward = Keyboard ? Controller.ActionUp : Controller.MoveUp;
        game_button_state Reverse = Keyboard ? Controller.ActionDown : Controller.MoveDown;
        ForwardThrust |= Forward.EndedDown != 0;
        ReverseThrust |= Reverse.EndedDown != 0;
        // Even a tap completed between updates must interrupt automatic thrust.
        Manual |= Controller.MoveLeft.EndedDown || Controller.MoveRight.EndedDown ||
                  WasPressed(Controller.MoveLeft) || WasPressed(Controller.MoveRight) ||
                  Forward.EndedDown || Reverse.EndedDown || WasPressed(Forward) || WasPressed(Reverse);
        bool Reset = WasPressed(Keyboard ? Controller.MoveDown : Controller.ActionDown);
        bool Legacy = Input->Maneuver.PlaybackVersion && Input->Maneuver.PlaybackVersion < 9;
        bool Circular = Keyboard ? (Reset && (Legacy ? Controller.MoveUp.EndedDown || WasPressed(Controller.MoveUp)
                                                    : Input->CircularReset))
                                 : WasPressed(Controller.ActionLeft);
        if(Reset || Circular)
        {
            Planner.Cancel();
            *Ship = MakeInitialShip(Body, Circular);
            State->Roll = 0;
            State->ThrustN = 0;
            State->FuelUsedKg = 0;
            State->SimulationSeconds = 0;
            State->Node = {};
            State->WaitForWarpRelease = false;
            State->Crashed = false;
            State->LegCount = 0;
            State->Target = 0;
            State->ArrivalSetting = 0;
            State->DisplayFrame = 0;
            Trail->Next = Trail->Count = 0;
#if HANDMADE_INTERNAL
            if(Stats)
            {
                DebugTrackCoast(Stats, *Ship, Body, true);
                Stats->TimeScale = 1;
                Stats->Steps = 0;
                Stats->EngineAccelMS2 = 0;
            }
#endif
            return;
        }
    }

    maneuver_input Controls = Input->Maneuver;
    maneuver_node &Node = State->Node;
    if(!SimulateBurn && Planner.Pending)
    {
        if(Manual || State->Crashed || Controls.PlaybackVersion || Controls.TargetAction ||
           Controls.AltitudeStepKm || Controls.Width || Controls.MoveSeconds || Controls.ChangeMS || Controls.Toggle)
        {
            Planner.Cancel();
            if(Controls.Toggle != ToggleHohmann) Controls.Toggle = 0;
        }
        else Planner.Poll(State, &Controls);
    }
    // A queued itinerary is independent of a burn or coast already in progress.
    // Cancel pending work above before removing the snapshot it was solving.
    if(!Controls.PlaybackVersion && Controls.TargetAction == ClearPlan)
    {
        State->LegCount = 0;
        memset(State->Legs, 0, sizeof(State->Legs));
        DisplayPlan = {};
        if((TransferSelected(State) || !Node.Visible()) && !Node.Automatic() && !Node.Cruising)
        {
            State->Target = 0;
            State->ArrivalSetting = 0;
            State->DepartureIndex = 0;
            Node = {};
        }
        Controls = {};
    }
    State->ThrustN = 0;
    if(State->Crashed) return;
    // Roll is independent of orbital steering, autopilot and time warp.
    int Bank = (Input->RollRight != 0) - (Input->RollLeft != 0);
    if(Bank)
    {
        State->Roll = remainder(State->Roll + Bank*MaxTurnRate*DeltaTime, 2.0*Pi64);
        // The platform passes a float dt. Drop sub-pixel roundoff after a
        // full revolution so level flight samples the same sky pixels.
        if(fabs(State->Roll) < 1.e-6) State->Roll = 0;
    }
    if(Controls.TargetAction == SetItinerary)
    {
        if(!Node.Automatic() && !Node.Cruising)
        {
            int Origin = LocalBody(SystemAtTime(State->SimulationSeconds), Ship->Position);
            confirmed_leg Legs[ArrayCount(State->Legs)] = {};
            int Count = BuildStops(Origin, Controls.Itinerary, Legs);
            if(Count)
            {
                memcpy(State->Legs, Legs, sizeof(Legs));
                State->LegCount = (uint8)Count;
                State->DepartureIndex = (uint8)TargetIndex(Legs[Count-1].Target);
                State->ArrivalSetting = 0;
                State->Target = 0;
                Node = {};
                DisplayPlan = {};
            }
        }
        Controls = {};
    }
    if(!Controls.PlaybackVersion && Controls.ToggleFrame == AutoFrame) State->DisplayFrame = 0;
    else if(!Controls.PlaybackVersion &&
            (Controls.ToggleFrame == CycleMapFrame || Controls.ToggleFrame == CycleCockpitFrame))
        CycleVisibleFrame(State, Controls.ToggleFrame == CycleCockpitFrame);
    if(!Controls.PlaybackVersion && Controls.Toggle == ToggleHohmann && TransferSelected(State))
    {
        // A local preview replaces the destination, never an active burn.
        if(Node.Automatic() || Node.Cruising) Controls.Toggle = 0;
        else
        {
            State->Target = 0;
            State->ArrivalSetting = 0;
            Node = {};
        }
    }
    else if(!Controls.PlaybackVersion && Controls.TargetAction == CycleTarget)
    {
        bool Selected = TransferSelected(State);
        celestial_system System = SystemAtTime(State->SimulationSeconds);
        int Origin = LocalBody(System, Ship->Position);
        // A small satellite can hold a local orbit even under stronger parent gravity.
        if(Node.DeltaVMode == delta_v_mode::Capture && Node.Pilot == pilot_mode::Complete &&
           !ParkingOrbitIssue(System.Bodies[Node.ReferenceIndex], *Ship))
            Origin = Node.ReferenceIndex;
        if(State->LegCount) Origin = TargetIndex(State->Legs[State->LegCount - 1].Target);
        State->DepartureIndex = (uint8)Origin;
        bool WasSolar = SolarGoal(State);
        State->Target = NextTarget(State->Target, Origin, BodyCount);
        if(Selected != TransferSelected(State) || WasSolar != SolarGoal(State)) State->ArrivalSetting = 0;
        if(!Selected && State->LegCount && Origin != SunIndex && !SolarGoal(State))
            State->ArrivalSetting = State->Legs[State->LegCount - 1].Setting;
        Node = {};
        State->WaitForWarpRelease = true;
    }
    if(!TransferSelected(State) && !DraftingStop(State) && Controls.AltitudeStepKm && !Controls.PlaybackVersion &&
       !Node.Automatic() && !Node.Cruising && (!Node.Visible() || Node.IsHohmann() || Node.DeltaVMode == delta_v_mode::Unavailable))
    {
        real64 Alt = HohmannAltitude(State);
        real64 Step = Controls.AltitudeStepKm;
        real64 Next = Step > 0 ? floor(Alt / Step + 1) * Step : ceil(Alt / -Step - 1) * -Step;
        bool Replan = Node.Visible() && !Node.Held && Node.DeltaVMode == delta_v_mode::TargetRadius;
        State->ArrivalSetting = (uint16)fmin(40000, fmax(100, Next));
        Node = {};
        if(Replan) Controls.Toggle = ToggleHohmann;
    }
    if(TransferSelected(State) && Controls.AltitudeStepKm && !Controls.PlaybackVersion &&
       !Node.Automatic() && !Node.Cruising && (!Node.Visible() ||
       (Node.DeltaVMode == delta_v_mode::Transfer && (!Node.Held || Node.Pilot == pilot_mode::Blocked))))
    {
        if(SolarGoal(State))
        {
            int Units = State->ArrivalSetting ? State->ArrivalSetting : DefaultSolarRadius;
            State->ArrivalSetting = (uint16)fmin(15000, fmax(5000, Units + Controls.AltitudeStepKm));
        }
        else State->ArrivalSetting = (uint16)fmin(2000, fmax(100, FinalAltitudeKm(State) + Controls.AltitudeStepKm));
        Node = {};
    }
    if(!Controls.PlaybackVersion && !Node.Automatic() && !Node.Cruising)
    {
        if(Controls.TargetAction == AddToPlan && !Node.Visible())
            AppendDestination(State);
        if(Controls.Toggle == 1 && !Node.Visible() && State->LegCount)
            SelectLeg(State, State->Legs[0]);
    }
    if(Controls.Toggle && !Node.Visible() && !Controls.PlaybackVersion &&
       TransferSelected(State) && Planner.Thread.joinable() && Memory->PermanentStorage == State &&
       !InCaptureRange(SystemAtTime(State->SimulationSeconds), State, Route(State)))
    {
        if(!Manual && !Controls.Width && !Controls.MoveSeconds && !Controls.ChangeMS)
            Planner.Start(*State, Controls.Execute);
        Controls.Toggle = Controls.Execute = false;
    }
    bool Editing = Controls.Toggle || Controls.Width > 0 || Controls.MoveSeconds || Controls.ChangeMS;
    // M and its confirmation may arrive between the same two physics ticks.
    if(Controls.Toggle && Controls.Execute && !Controls.LegacyDeltaV && !Manual && !Node.Visible())
    {
        EditManeuver(Body, &Node, State, Controls);
        Editing = false;
    }
    int RequestedScale = FlightTimeScale(Input);
    if(Node.Cruising && (Manual || Editing || Controls.Execute))
    {
        Node.Cruising = false;
        State->WaitForWarpRelease = RequestedScale > 1;
    }
    if(RequestedScale == 1) State->WaitForWarpRelease = false;
    if(Node.Automatic() && (Manual || Editing || Controls.Execute))
    {
        Node.Pilot = pilot_mode::Cancelled;
        if(Node.FiredSeconds == 0) Node.Held = false;
        State->WaitForWarpRelease = RequestedScale > 1;
    }
    else if(Controls.Execute && !Manual && !Editing && Node.Visible() && !Node.Held)
    {
        ArmManeuver(Body, State);
        // A rejected burn must not coast past the node in the same fast-forward tick.
        if(!Node.Automatic() && RequestedScale > 1) State->WaitForWarpRelease = true;
    }

    if(Node.DeltaVMode == delta_v_mode::Correction && !Node.Held && !Node.Automatic() && !Manual &&
       Node.Seconds <= 0.1 && !Editing)
    {
        maneuver_input Skip = {};
        Skip.Toggle = true;
        EditManeuver(Body, &Node, State, Skip);
    }
    if(Node.Cruising && Node.IsTransfer() && !Node.CheckedMidcourse)
    {
        real64 Left = Node.Seconds + Node.ArrivalSeconds;
        if(Route(State).Destination == SunIndex)
        {
            if(Left < 2 * 86400)
            {
                Node.CheckedMidcourse = true;
                solar_pass Pass = SolarPass(*Ship, FlightEpoch(State), Route(State).TargetRadius());
                if(Pass.Reached) Node.ArrivalSeconds = (real32)(Pass.Seconds - Node.Seconds);
                else Node.Cruising = false;
            }
        }
        else if(!PlanetTransfer(Route(State)) && Left <= 0.5 * Node.ArrivalSeconds) CheckMidcourse(State);
    }
    if(Planner.Pending && RequestedScale > 1) State->WaitForWarpRelease = true;
    if(State->WaitForWarpRelease) RequestedScale = 1;
    if((Node.IsTransfer() || Node.IsHohmann() || Node.DeltaVMode == delta_v_mode::Capture) && Node.Automatic())
        RequestedScale = KeyboardWarp[2];
    if(Node.Cruising)
    {
        real64 Left = Node.Seconds + Node.ArrivalSeconds - (Node.IsHohmann() ? 120 : 300);
        RequestedScale = (int)fmax(1, fmin(KeyboardWarp[2], floor(Left / DeltaTime)));
        if(RequestedScale == 1)
        {
            Node.Cruising = false;
            State->WaitForWarpRelease = true;
        }
    }
    flight_command Command = {};
    if(Node.Automatic())
    {
        Command = PilotCommand(State, RequestedScale, DeltaTime);
        if(Command.Scale == 1 && RequestedScale > 1) State->WaitForWarpRelease = true;
    }
    else
    {
        UpdateShipRotation(Ship, Input, DeltaTime);
        Command = {RequestedScale, (ForwardThrust - ReverseThrust) * MaxThrustN, 0, DeltaTime};
    }
    real64 FuelKg = FuelRemaining(State);
    bool OnSurface = OnBodySurface(Body, Ship->Position);
    engine_burn Burn = OnSurface ? engine_burn{} : PlanBurn(FuelKg, Command.ThrustN, Command.Duration);
    // Burns run at 1x so a single key press cannot apply minutes of thrust.
    int Scale = Burn.Seconds > 0 ? 1 : Command.Scale;
    // Use the effective scale after autopilot and burn limits, once per tick.
    // Advance the simulation clock once per update.
    real64 Elapsed = DeltaTime * Scale;
    flight_epoch Start = FlightEpoch(State);
    int TrailFrame = FrameIndex(State);
    if(!State->LegacyStaticMap) State->SimulationSeconds += Elapsed;
    AdvanceManeuver(Body, &Node, *Ship, FuelKg, Elapsed, Burn.Seconds, Start);
    // Group at most 200 fixed ticks per step, matching the old 200x precision.
    constexpr int MaxScalePerStep = 200;
    int Steps = (Scale + MaxScalePerStep - 1) / MaxScalePerStep;
    // Keep the same 85-second step limit on distant solar coasts at higher warp.
    if(SolarGoal(State) && Length(Ship->Position) > 2000000)
        Steps = (int)fmax(1, ceil(Elapsed / 85.0));
    flight_cursor Cursor(Start);
    if(Node.Cruising && PlanetTransfer(Route(State)))
        Steps = PlanetSubsteps(Cursor.System, *Ship, Elapsed);
    real64 StepSeconds = Elapsed / Steps;
    for(int I = 0; I < Steps; ++I)
    {
        SampleTrail(Trail, TrailFrame ? Ship->Position - Cursor.System.Bodies[TrailFrame].Position : Ship->Position);
        bool Flying = Command.Delay <= 0 || Cursor.Advance(Body, Ship, Command.Delay);
        if(Flying && Burn.Seconds > 0)
        {
            // Burns always run at 1x. On depletion, coast for the rest of the tick.
            Assert(Steps == 1);
            v2 Engine = ShipForward(Ship->Rotation) * Burn.AccelKmS2;
            real64 Ignition = Cursor.Elapsed;
            Flying = Cursor.Advance(Body, Ship, Burn.Seconds, Engine);
            real64 Fraction = Flying || !Start.SystemGravity ? 1.0 : (Cursor.Elapsed - Ignition) / Burn.Seconds;
            State->FuelUsedKg = fmin(FuelCapacityKg, State->FuelUsedKg + Burn.FuelKg * Fraction);
            if(Flying && FuelRemaining(State)>0) State->ThrustN=Command.ThrustN;
        }
        real64 Coast = StepSeconds - Command.Delay - Burn.Seconds;
        if(Flying && Coast > 0) Flying = Cursor.Advance(Body, Ship, Coast);
#if HANDMADE_INTERNAL
        if(Stats)
        {
            DebugTrackCoast(Stats, *Ship, Body, Burn.Seconds > 0);
            real64 Remaining = FuelRemaining(State);
            Stats->EngineAccelMS2 = Flying && Burn.Seconds > 0 && Remaining > 0 ?
                1000.0 * EngineAcceleration(DryMassKg + Remaining, Command.ThrustN) : 0.0;
            Stats->TimeScale = Scale;
            Stats->Steps = I + 1;
        }
#endif
        if(!Flying)
        {
            // Surface contact ends the flight for every body, including future planets.
            if(Start.SystemGravity) State->SimulationSeconds = Start.Seconds + Cursor.Elapsed;
            State->Crashed = true;
            State->ThrustN = 0;
            Node = {};
            return;
        }
    }
    if(Node.Pilot == pilot_mode::Burning)
    {
        if(Node.FiredSeconds >= Node.Original.BurnSeconds - 1.e-9)
        {
            FinishManeuver(Node.ReferenceIndex ?
                           SystemAtTime(State->SimulationSeconds).Bodies[Node.ReferenceIndex] : Body, State);
            if(SimulateBurn) return;
            if(Node.DeltaVMode == delta_v_mode::Capture && TransferSelected(State))
            {
                transfer_route Leg = Route(State);
                if(State->LegCount && Node.ReferenceIndex == TargetIndex(State->Legs[0].Target))
                {
                    AdvancePlan(State);
                    State->WaitForWarpRelease = true;
                }
                else if(Leg.Destination != TargetIndex(State->Target) && Node.ReferenceIndex == Leg.Destination)
                {
                    celestial_system System = SystemAtTime(State->SimulationSeconds);
                    const celestial_body &Stop = System.Bodies[Leg.Destination];
                    if(!ParkingOrbitIssue(Stop, *Ship))
                    {
                        State->DepartureIndex = (uint8)Leg.Destination;
                        Node = {}; // M plans the next leg. Never arm it automatically.
                        State->WaitForWarpRelease = true;
                    }
                }
            }
            Node.Cruising = Node.IsTransfer();
            if(Node.Cruising && Route(State).Destination == SunIndex)
            {
                solar_pass Pass = SolarPass(*Ship, FlightEpoch(State), Route(State).TargetRadius());
                Node.ArrivalSeconds = (real32)(Pass.Seconds - Node.Seconds);
                Node.Cruising = SolarBudget(Pass, FuelRemaining(State));
            }
            else if(Node.Cruising && PlanetTransfer(Route(State)))
            {
                flight_prediction Coast;
                transfer_route Trip = Route(State);
                PlanetPass(*Ship, FlightEpoch(State), Trip.Destination, Node.ArrivalSeconds, &Coast, SunIndex);
                Node.Cruising = ArrivalFeasible(Coast, Trip, FuelRemaining(State));
                Node.ArrivalSeconds = (real32)(Coast.TargetTime - Node.Seconds);
            }
            else if(Node.Cruising)
            {
                flight_prediction Coast;
                PredictFlight(Body, &Coast, *Ship, 0, FlightEpoch(State), nullptr, false, Route(State).Destination, true);
                Node.ArrivalSeconds = (real32)(Coast.TargetTime - Node.Seconds);
                if(!ArrivalFeasible(Coast, Route(State), FuelRemaining(State)))
                    Node.Cruising = false;
            }
            else if(Node.DeltaVMode == delta_v_mode::TargetRadius && !TransferSelected(State))
            {
                flight_prediction Coast;
                celestial_body Local = SystemAtTime(State->SimulationSeconds).Bodies[Node.ReferenceIndex];
                PredictFlight(Body, &Coast, *Ship, 0, FlightEpoch(State), Node.ReferenceIndex ? &Local : nullptr);
                bool Raise = Local.RadiusKm + Node.TargetAltitudeKm > Length(Ship->Position - Local.Position);
                real64 Wait = Raise ? Coast.SecondsToAp : Coast.SecondsToPe;
                orbit_marker Marker = Raise ? Coast.Ap : Coast.Pe;
                if(Wait > 0 && Marker.Visible && fabs(Marker.AltitudeKm - Node.TargetAltitudeKm) < 100)
                {
                    Node.ArrivalSeconds = (real32)(Wait - Node.Seconds);
                    Node.Cruising = Wait > 120;
                }
            }
#if HANDMADE_INTERNAL
            if(Stats) Stats->EngineAccelMS2 = 0;
#endif
        }
        else if(Burn.Seconds == 0 || FuelRemaining(State) == 0) Node.Pilot = pilot_mode::Blocked;
    }
    if(Editing) EditManeuver(Body, &Node, State, Controls);
}

// At interplanetary distances even a fraction of a physics tick matters.
// Rehearse the real fixed-tick burn on a copy, adjusting only the departure
// time. Never arm an unverified approach or spend fuel during the rehearsal.
internal bool
RefinePlanetDeparture(game_state *State, maneuver_preview *Plan)
{
    transfer_route Trip = Route(State);
    real64 When = State->Node.Seconds;
    real64 Previous = 0, LastError = 0;
    parking_coast Parking;
    Parking.Begin(State, When + 5);
    flight_prediction Path;
    for(int I = 0; I < 7; ++I)
    {
        game_state Copy = *State;
        maneuver_node &Node = Copy.Node;
        Node.Seconds = When;
        Path.ReachedNode = Parking.Sample(When, &Path.AtNode);
        Node.Original = TransferBurn(State, Path, Node.DeltaVMS, When, Parking);
        if(!Node.Original.Valid || !Node.Original.Feasible || When < Node.Original.BurnSeconds * 0.5 + 5) return false;
        Node.Held = true;
        Node.Pilot = pilot_mode::Turning;
        game_memory Memory = {};
        game_input Idle = {};
        for(int Tick = 0; Tick < 50000 && Node.Automatic() && !Copy.Crashed; ++Tick)
            UpdateFlight(Earth, &Copy, &Idle, PlanetTick, &Memory, true);
        if(Node.Pilot != pilot_mode::Complete || Copy.Crashed) return false;
        PlanetPass(Copy.Ship, FlightEpoch(&Copy), Trip.Destination, Node.ArrivalSeconds, &Path, SunIndex);
        if(!Path.TargetTime) return false;
        real64 Error = PlanetMiss(Path, Trip);
        if(fabs(Error) < 5 && ArrivalFeasible(Path, Trip, FuelRemaining(&Copy)))
        {
            *Plan = Node.Original;
            Plan->After = Copy.Ship;
            State->Node.Seconds = When;
            State->Node.ArrivalSeconds = (real32)(Path.TargetTime - Node.Seconds);
            return true;
        }
        real64 Change = I == 0 ? 0.001 : -Error * (When - Previous) / (Error - LastError);
        if(!isfinite(Change) || fabs(Change) > 3 || When + Change < 0) return false;
        Previous = When;
        LastError = Error;
        When += Change;
    }
    return false;
}

// Local marker coordinates are in pixels with +Y forward. Flip Y only for display.
internal v2
ShipVertexToScreen(v2 Center, v2 Local, real64 Rotation)
{
    v2 Offset = Rotate(Local, Rotation);
    return Center + v2{Offset.X, -Offset.Y};
}

#if HANDMADE_SLOW
internal void
TestAutopilot()
{
    // Use a synthetic duration so changing the engine or fuel does not break timing tests.
    game_state State = {};
    maneuver_node &Node = State.Node;
    Node = {600, 100};
    Node.Held = true;
    Node.Original.BurnSeconds = 3.0;
    Node.Original.Direction = ShipForward(0);
    constexpr real64 Dt = 1.0 / 120.0;
    flight_command Fast = PilotCommand(&State, KeyboardWarp[2], Dt);
    Assert(Fast.Scale > 1 && Fast.Scale * Dt <= 600 - 1.5);
    Assert(Fast.ThrustN == 0);
    Node.Seconds = 1.5 + 0.25 * Dt;
    flight_command First = PilotCommand(&State, KeyboardWarp[2], Dt);
    Assert(First.Scale == 1 && fabs(First.Delay - 0.25 * Dt) < 1.e-9);
    Assert(fabs(First.Duration - 0.75 * Dt) < 1.e-9);
    Node.Seconds = -1.5 + 0.5 * Dt;
    Node.FiredSeconds = 3.0 - 0.5 * Dt;
    flight_command Last = PilotCommand(&State, KeyboardWarp[2], Dt);
    Assert(Last.Scale == 1 && Last.Delay == 0 && fabs(Last.Duration - 0.5 * Dt) < 1.e-9);
    State.Ship.Rotation = Pi64 - 0.01;
    Assert(fabs(TurnToHeading(State.Ship, ShipForward(-Pi64 + 0.01)) - 0.02) < 1.e-9);

    // Exercise the full input path, including a warp key held across a refusal.
    game_memory Memory = {};
    game_input Input = {};
    Input.WarpKeys = 4;
    Input.Maneuver.Execute = true;
    State.Ship = {Earth.Position + v2{7000, 0}, {0, sqrt(Earth.Mu / 7000)}};
    Node = {600, 0};
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(Node.Pilot == pilot_mode::Blocked && !Node.Held && State.WaitForWarpRelease);
    Input.Maneuver = {};
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(fabs(Node.Seconds - (600 - 2 * Dt)) < 1.e-9 && State.FuelUsedKg == 0);
    Input.WarpKeys = 0;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(!State.WaitForWarpRelease);

    // A short steering tap must cancel an active burn before it spends more fuel.
    Node = {0, -100};
    Node.Held = true;
    Node.Pilot = pilot_mode::Burning;
    Node.Original.BurnSeconds = 3.0;
    Node.FiredSeconds = 1.5;
    Input.Controllers[0].IsConnected = true;
    if(FuelCapacityKg > FuelFlowKgPerSecond(MaxThrustN)*Dt && MaxThrustN > 0)
    {
        game_state Rolling = State;
        Rolling.Node.Original.Direction = ShipForward(Rolling.Ship.Rotation);
        game_state Level = Rolling;
        UpdateFlight(Earth, &Level, &Input, Dt, &Memory);
        Input.RollLeft = 1;
        UpdateFlight(Earth, &Rolling, &Input, Dt, &Memory);
        Assert(Rolling.Roll < 0 && Rolling.Node.Pilot == pilot_mode::Burning);
        Assert(Rolling.ThrustN == MaxThrustN && Rolling.FuelUsedKg > 0);
        Assert(Rolling.FuelUsedKg == Level.FuelUsedKg);
        Assert(Length(Rolling.Ship.Velocity - Level.Ship.Velocity) == 0);
        Assert(Length(Rolling.Ship.Position - Level.Ship.Position) == 0);
        Input.RollLeft = 0;
    }
    Input.Controllers[0].MoveLeft = {2, false};
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(Node.Pilot == pilot_mode::Cancelled && Node.FiredSeconds == 1.5);
    Assert(State.FuelUsedKg == 0);
}

internal void
TestShipRotation()
{
    constexpr real64 Tolerance = 1.0e-9;
    // Check a known quarter-turn independently of the configured steering speed.
    v2 Nose = ShipVertexToScreen({100, 100}, {0, 8}, Pi64 / 2.0);
    Assert(Length(Nose - v2{92, 100}) < Tolerance);

    constexpr int Ticks = 30;
    constexpr real64 Dt = 1.0 / 60.0;
    real64 ExpectedAngle = remainder(MaxTurnRate * (Ticks * Dt), 2.0 * Pi64);
    spacecraft Ship = {{7000.0, 0.0}, {0.0, 7.546}};
    game_input Input = {};
    game_controller_input *Keyboard = GetController(&Input, 0);
    Keyboard->IsConnected = true;
    Keyboard->MoveLeft.EndedDown = true;
    for(int Tick = 0; Tick < Ticks; ++Tick)
        UpdateShipRotation(&Ship, &Input, Dt);
    Assert(Ship.AngularVelocity == MaxTurnRate);
    Assert(fabs(remainder(Ship.Rotation - ExpectedAngle, 2.0 * Pi64)) < Tolerance);
    real64 BeforeRelease = Ship.Rotation;
    Keyboard->MoveLeft.EndedDown = false;
    UpdateShipRotation(&Ship, &Input, Dt);
    Assert(Ship.AngularVelocity == 0.0 && Ship.Rotation == BeforeRelease);

    game_controller_input *Pad = GetController(&Input, 1);
    Pad->IsConnected = true;
    Pad->IsAnalog = true;
    Pad->StickAverageX = 0.5f;
    UpdateShipRotation(&Ship, &Input, Dt);
    Assert(Ship.AngularVelocity == 0.0);
    Pad->MoveRight.EndedDown = true;
    for(int Tick = 0; Tick < Ticks; ++Tick)
        UpdateShipRotation(&Ship, &Input, Dt);
    Assert(Ship.AngularVelocity == -MaxTurnRate);
    Assert(fabs(Ship.Rotation) < Tolerance);
    Assert(Ship.Position.X == 7000.0 && Ship.Velocity.Y == 7.546);
}

internal void
TestCockpitRoll()
{
    constexpr real64 Dt = 1.0 / 120;
    game_memory Memory = {};
    game_input Input = {};
    auto &Keys = Input.Controllers[0];
    Keys.IsConnected = true;
    game_state State = {};
    State.Ship = MakeInitialShip(Earth);
    game_state Level = State;
    Input.RollRight = 1;
    Keys.ActionUp.EndedDown = true;
    game_input Straight = Input;
    Straight.RollRight = 0;
    for(int I=0; I<120; ++I)
    {
        UpdateFlight(Earth, &State, &Input, Dt, &Memory);
        UpdateFlight(Earth, &Level, &Straight, Dt, &Memory);
    }
    Assert(fabs(State.Roll - MaxTurnRate) < 1.e-9);
    Assert(State.Ship.Rotation == Level.Ship.Rotation && State.FuelUsedKg == Level.FuelUsedKg);
    Assert(Length(State.Ship.Position - Level.Ship.Position) == 0);
    Assert(Length(State.Ship.Velocity - Level.Ship.Velocity) == 0);
    Keys.ActionUp = {};
    Input.RollRight = 0;
    Input.RollLeft = 1;
    Keys.MoveUp.EndedDown = true;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(fabs(State.Roll - MaxTurnRate*(1-Dt)) < 1.e-9 && !State.ThrustN);

    // A tap of Z during warp still requests the default orbit. Only Shift+Z
    // selects a circular orbit, even if Shift has been released by tick time.
    Keys.MoveDown = {2,false};
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(!State.Roll && !State.FuelUsedKg && !State.ThrustN);
    Assert(Length(State.Ship.Velocity - MakeInitialShip(Earth).Velocity) == 0);
    Keys.MoveUp = {};
    Input.CircularReset = 1;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(Length(State.Ship.Velocity - MakeInitialShip(Earth,true).Velocity) == 0);
}

internal void
TestFlightVectors()
{
    constexpr real64 Tolerance = 1.0e-10;
    v2 Ship = Earth.Position + v2{7000.0, 0.0}; // km
    v2 Velocity = {0.0, 7.546}; // km/s

    v2 ToEarth = Earth.Position - Ship;
    Assert(Length(ToEarth) == 7000.0);
    Assert(Dot(ToEarth, Velocity) == 0.0);
    Assert(NormalizeOrZero(ToEarth).X == -1.0);
    Assert(Length(NormalizeOrZero({})) == 0.0);

    v2 Gravity = GravityAt(Earth, Ship);
    Assert(Gravity.X < 0 && Gravity.Y == 0);
    Assert(fabs(Length(Gravity) - Earth.Mu / (7000.0 * 7000.0)) < Tolerance);
    Assert(Length(GravityAt(Earth, Earth.Position - ToEarth * 2.0) * 4.0 - Gravity) < Tolerance);
    Assert(Length(GravityAt(Earth, Earth.Position)) == 0.0);

    real64 QuarterTurn = 0.5 * acos(-1.0);
    v2 Heading = Rotate({1.0, 0.0}, QuarterTurn);
    Assert(Length(Heading - NormalizeOrZero(Velocity)) < Tolerance);
}

internal void
TestCelestialBody()
{
    // A different origin, velocity, radius and GM expose hidden Earth assumptions.
    constexpr celestial_body Body = {{12000, -9000}, {4, -1}, 1000, 10000, "TEST", 0xFFFFFF};
    camera_state View = {};
    ResetCamera(Body, &View);
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - Body.Position) == 0);
    spacecraft Ship = MakeInitialShip(Body, true);
    Assert(Length(Ship.Position - Body.Position - v2{InitialOrbitRadiusKm, 0}) < 1.e-9);
    Assert(MeasureOrbit(Body, Ship).Eccentricity < 1.e-10);

    // At a radius of 2500 km, this body's circular speed is exactly 2 km/s.
    Ship.Position = Body.Position + v2{2500, 0};
    Ship.Velocity = Body.Velocity + v2{0, 2};
    Assert(Length(GravityAt(Body, Ship.Position) - v2{-0.0016, 0}) < 1.e-12);
    Assert(Length(GravityAt(Body, Body.Position)) == 0);
    orbit_info Orbit = MeasureOrbit(Body, Ship);
    Assert(Orbit.Bound && Orbit.Eccentricity < 1.e-10);
    flight_prediction Path;
    PredictFlight(Body, &Path, Ship, Orbit.PeriodSeconds / 4);
    Assert(Path.ReachedNode && !Path.Impact);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        Assert(Length(Path.AtNode.Position - Body.Position - v2{0, 2500}) < 0.1);
        maneuver_preview Plan = PreviewManeuver(Body, Path, 100, FuelCapacityKg);
        Assert(Plan.Valid && !Plan.Impact && Plan.Direction.X < -0.999);
        Assert(fabs(Plan.Orbit.PeriapsisKm - 2500) < 0.1);
    }

    Ship.Position = Body.Position + v2{1000.5, 0};
    Ship.Velocity = Body.Velocity + v2{-1, 0};
    bool Flying = StepFlight(Body, &Ship, 1.0);
    Assert(!Flying && Length(Ship.Position - Body.Position) == Body.RadiusKm);
    Assert(Length(Ship.Velocity - Body.Velocity) == 0);
}

internal void
TestOrbitReadout()
{
    v2 R = {0, 7000};
    v2 V = CircularVelocity(R, Earth.Mu);
    orbit_info Circle = MeasureOrbit(R, V, Earth.Mu);
    Assert(V.X < 0 && Dot(R, V) == 0);
    Assert(Circle.Bound && Circle.Eccentricity < 1.e-12);
    Assert(fabs(Circle.PeriapsisKm - 7000) < 1.e-8);
    Assert(fabs(Circle.ApoapsisKm - 7000) < 1.e-8);
    Assert(fabs(Circle.PeriodSeconds - 5828.52) < 0.01);
    orbit_info Ellipse = MeasureOrbit(R, V * sqrt(1.2), Earth.Mu);
    Assert(fabs(Ellipse.Eccentricity - 0.2) < 1.e-12);
    Assert(fabs(Ellipse.ApoapsisKm - 10500) < 1.e-8);
    orbit_info Escape = MeasureOrbit(R, {-Circle.EscapeSpeed, 0}, Earth.Mu);
    Assert(!Escape.Bound && Escape.PeriodSeconds == 0 && Escape.ApoapsisKm == 0);
    Assert(MeasureOrbit({}, V, Earth.Mu).CircularSpeed == 0);
}

internal void
TestHohmannTransfer()
{
    // Fixed fixtures keep the experiment independent of live engine tuning.
    constexpr real64 Mu = 398600.435507;
    constexpr real64 Exhaust = 320.0 * 9.80665;
    hohmann_transfer P = PlanHohmann(7000, 10000, Mu, 6000, 4000, Exhaust, 200000);
    Assert(P.Feasible && fabs(P.TransferSeconds - 3899.50406) < 0.001);
    Assert(fabs(P.FirstSeconds - 28.89855) < 0.001 && fabs(P.SecondSeconds - 21.73981) < 0.001);
    Assert(fabs(P.FirstFuelKg + P.SecondFuelKg - 3227.29739) < 0.001);
    Assert(!PlanHohmann(7000, 10000, Mu, 6000, 10, Exhaust, 200000).Feasible);
    Assert(!PlanHohmann(7000, 10000, Mu, 6000, 4000, Exhaust, 0).Feasible);
    real64 V1 = sqrt(Mu / 7000) + P.DepartureMS * 0.001;
    orbit_info Transfer = MeasureOrbit({7000, 0}, {0, V1}, Mu);
    Assert(fabs(Transfer.ApoapsisKm - 10000) < 1.e-7);
    real64 V2 = V1 * 7000 / 10000 + P.ArrivalMS * 0.001;
    Assert(fabs(V2 - sqrt(Mu / 10000)) < 1.e-10);

    // The single-node solver also works away from a circular starting orbit.
    real64 DV;
    v2 Start = {7000, 0}, End = {10000, 0};
    Assert(SolveNodeDeltaV(Start, CircularVelocity(Start, Mu), 10000, Mu, &DV) == delta_v_mode::TargetRadius);
    Assert(fabs(DV - P.DepartureMS) < 1.e-8);
    Assert(SolveNodeDeltaV(End, {0, -V1 * 0.7}, 10000, Mu, &DV) == delta_v_mode::Circularize);
    Assert(fabs(DV - P.ArrivalMS) < 1.e-8);
    Assert(SolveNodeDeltaV(End, CircularVelocity(End, Mu), 7000, Mu, &DV) == delta_v_mode::TargetRadius);
    Assert(fabs(DV + P.ArrivalMS) < 1.e-8);
    v2 InFlight = {0.5, 7.55};
    Assert(SolveNodeDeltaV(Start, InFlight, 10000, Mu, &DV) == delta_v_mode::TargetRadius);
    v2 After = InFlight + NormalizeOrZero(InFlight) * (DV * 0.001);
    Assert(fabs(MeasureOrbit(Start, After, Mu).ApoapsisKm - 10000) < 1.e-7);
    Assert(SolveNodeDeltaV(Start, {}, 10000, Mu, &DV) == delta_v_mode::Unavailable && DV == 0);
    Assert(SolveNodeDeltaV(Start, {0.5, 7.55}, 7000, Mu, &DV) == delta_v_mode::Unavailable);
}

internal void
TestFlightPrediction()
{
    flight_prediction Path;
    spacecraft Ship = {Earth.Position + v2{7000, 0}, {0, sqrt(Earth.Mu / 7000)}, 0, 0};
    PredictFlight(Earth, &Path, Ship);
    Assert(!Path.Impact && Path.Count > 0 && Path.Count < ArrayCount(Path.Points));
    Assert(!Path.Pe.Visible && !Path.Ap.Visible && Path.SecondsToAp < 0);
    // Euler experiments deliberately accumulate more drift over a full orbit.
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        Assert(Length(Path.Points[Path.Count - 1] - Ship.Position) < 0.5);
    }

    // A clockwise ellipse with e = 0.2 and known apsides.
    Ship.Velocity = {0, -sqrt(1.2 * Earth.Mu / 7000)};
    PredictFlight(Earth, &Path, Ship);
    Assert(Path.Pe.Visible && Path.Ap.Visible);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        real64 HalfPeriod = Pi64 * 8750 * sqrt(8750 / Earth.Mu);
        Assert(fabs(Path.SecondsToAp - HalfPeriod) < 1.0);
    }
    Assert(fabs(Path.Pe.AltitudeKm - 629) < 1.e-6);
    Assert(fabs(Path.Ap.AltitudeKm - 4129) < 1.e-6);
    Assert(Length(Path.Ap.Position - (Earth.Position + v2{-10500, 0})) < 1.e-6);

    Ship.Velocity = {0, 11};
    PredictFlight(Earth, &Path, Ship);
    Assert(Path.Pe.Visible && !Path.Ap.Visible);
    Assert(!Path.Impact && Path.Count > 0);
    Assert(Length(Path.Points[Path.Count - 1] - Earth.Position) > 100000);

    Ship.Velocity = {0, 5};
    PredictFlight(Earth, &Path, Ship);
    Assert(Path.Impact && Path.Count > 0);
    Assert(!Path.Pe.Visible && Path.Ap.Visible);
    Ship.Position = Path.Points[Path.Count - 1];
    Assert(fabs(Length(Ship.Position - Earth.Position) - Earth.RadiusKm) < 1.e-8);
    PredictFlight(Earth, &Path, Ship);
    Assert(!Path.Impact && Path.Count == 0);
    Assert(!Path.Pe.Visible && !Path.Ap.Visible);
}

#if HANDMADE_INTERNAL
internal void
TestManeuver()
{
    game_state State = {};
    ResetCamera(Earth, &State.Camera);
    v2 R = {7000, 0};
    State.Ship = {Earth.Position + R, CircularVelocity(R, Earth.Mu), 0, 0};
    maneuver_node Node = {};
    maneuver_input Input = {};
    Input.Toggle = ToggleHohmann;
    EditManeuver(Earth, &Node, &State, Input);
    real64 Lead = Node.Seconds;
    Assert(Lead > 0 && Lead < 60 && Node.DeltaVMode != delta_v_mode::Manual && !Node.Automatic());
    if constexpr(FlightIntegrator == integrator::VelocityVerlet && DefaultHohmannAltitudeKm == 3629)
        Assert(fabs(Node.DeltaVMS - 638.79) < 0.01);
    AdvanceManeuver(Earth, &Node, State.Ship, 4000, Lead, 0);
    Assert(Node.Seconds == 0 && Node.Visible() && Node.Original.Valid);
    AdvanceManeuver(Earth, &Node, State.Ship, 4000, 30, 0);
    Assert(Node.Seconds == -30 && Node.FiredSeconds == 0 && Node.Visible());
    EditManeuver(Earth, &Node, &State, Input);
    Assert(!Node.Visible());

    EditManeuver(Earth, &Node, &State, Input);
    Input = {};
    Input.MoveSeconds = 60;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.Seconds == Lead + 60 && Node.DeltaVMode != delta_v_mode::Manual);
    real64 Suggested = Node.DeltaVMS;
    Input = {};
    Input.ChangeMS = -1;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.DeltaVMode == delta_v_mode::Manual && Node.DeltaVMS == Suggested - 1);
    Input = {};
    Input.MoveSeconds = -60;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.DeltaVMS == Suggested - 1);
    Node = {};
    Input = {};
    Input.Toggle = Input.LegacyDeltaV = true;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.DeltaVMode == delta_v_mode::Manual && Node.DeltaVMS == 100);

    flight_prediction Path;
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        // In this camera the north point of the circle is 210 px above center.
        Input = {};
        Input.Width = 1920;
        Input.Height = 1080;
        Input.Click = {960, 330};
        EditManeuver(Earth, &Node, &State, Input);
        real64 Period = MeasureOrbit(R, State.Ship.Velocity, Earth.Mu).PeriodSeconds;
        Assert(fabs(Node.Seconds - 0.25 * Period) < 1.0);
        maneuver_node Burn = {1, 100};
        AdvanceManeuver(Earth, &Burn, State.Ship, 4000, 0.5, 0.5);
        Assert(Burn.Held && Burn.Original.Valid);
        real64 PlannedFuel = Burn.Original.FuelKg;
        AdvanceManeuver(Earth, &Burn, State.Ship, 3900, 2, 0.25);
        Assert(Burn.Seconds < 0 && Burn.FiredSeconds == 0.75 && Burn.Original.FuelKg == PlannedFuel);
        EditManeuver(Earth, &Burn, &State, Input);
        Assert(!Burn.Held && Burn.FiredSeconds == 0 && Burn.Seconds == Node.Seconds);
        PredictFlight(Earth, &Path, State.Ship, Node.Seconds);
        Assert(Path.ReachedNode && Length(Path.AtNode.Position - Earth.Position - v2{0, 7000}) < 1);
        hohmann_transfer H = PlanHohmann(7000, 10000, Earth.Mu, DryMassKg, FuelCapacityKg,
                                         ExhaustVelocityMS, MaxThrustN);
        maneuver_preview Raise = PreviewManeuver(Earth, Path, H.DepartureMS, FuelCapacityKg);
        Assert(Raise.Valid && Raise.Direction.X < -0.99);
        Assert(fabs(Raise.Orbit.ApoapsisKm - 10000) < 1);
        Assert(fabs(Raise.FuelKg - H.FirstFuelKg) < 1.e-6);
        maneuver_preview Lower = PreviewManeuver(Earth, Path, -H.DepartureMS, 0);
        Assert(Lower.Valid && !Lower.Feasible && Lower.Direction.X > 0.99);
        Assert(Lower.Orbit.PeriapsisKm < Earth.RadiusKm);
        PredictFlight(Earth, &Path, Lower.After);
        Assert(Path.Impact);

        // Both markers must snap to the crossing even when one pixel spans many seconds.
        State.Ship = Raise.After;
        StepFlight(Earth, &State.Ship, 1.0);
        PredictFlight(Earth, &Path, State.Ship, 0, FlightEpoch(&State));
        Assert(Path.SecondsToPe > 0 && Path.SecondsToAp > 0);
        maneuver_input Open = {};
        Open.Toggle = ToggleHohmann;
        maneuver_node Auto = {};
        State.ArrivalSetting = 5000;
        EditManeuver(Earth, &Auto, &State, Open);
        Assert(fabs(Auto.Seconds - Path.SecondsToPe) < 0.1 && Auto.DeltaVMS > 0);
        State.ArrivalSetting = 300;
        Auto = {};
        EditManeuver(Earth, &Auto, &State, Open);
        Assert(fabs(Auto.Seconds - Path.SecondsToAp) < 0.1 && Auto.DeltaVMS < 0);
        State.ArrivalSetting = 0;
        State.Camera.ViewHeightKm = 144000;
        camera_2d View = MakeCamera(Earth.Position, Input.Width, Input.Height, State.Camera.ViewHeightKm);
        Input.Click = WorldToScreen(View, Path.Ap.Position) + v2{4, 3};
        Assert(PickManeuverTime(Earth, &State, Input) == Path.SecondsToAp);
        if constexpr(DefaultHohmannAltitudeKm == 3629)
        {
            // A new click after cutoff only previews another burn, it never arms it.
            Node = {};
            Node.Held = true;
            Node.Pilot = pilot_mode::Complete;
            Node.DeltaVMode = delta_v_mode::TargetRadius;
            EditManeuver(Earth, &Node, &State, Input);
            Assert(Node.DeltaVMode == delta_v_mode::Circularize && !Node.Automatic() && !Node.Held);
            Assert(fabs(Node.DeltaVMS - H.ArrivalMS) < 0.5);
        }
        Input.Click = WorldToScreen(View, Path.Pe.Position) + v2{-3, 4};
        Assert(PickManeuverTime(Earth, &State, Input) == Path.SecondsToPe);
    }
    State.Ship.Velocity = {};
    PredictFlight(Earth, &Path, State.Ship, 600);
    Assert(Path.Impact && !Path.ReachedNode);
    Assert(!PreviewManeuver(Earth, Path, 100, FuelCapacityKg).Valid);
}
#endif

internal void
TestEngineThrust()
{
    // Use fixed fixtures so tuning the live mass or engine cannot break these checks.
    constexpr real64 Dt = 1.0 / 120.0;
    real64 A = EngineAcceleration(10000, 200000);
    Assert(fabs(A - 0.020) < 1.e-12);
    Assert(EngineAcceleration(20000, 200000) == A * 0.5);
    Assert(EngineAcceleration(10000, 400000) == A * 2);
    Assert(EngineAcceleration(10000, -200000) == -A);
    Assert(EngineAcceleration(10000, 0) == 0);
    Assert(Length(ShipForward(0) - v2{0, 1}) < 1.e-12);
    Assert(Length(ShipForward(Pi64 / 2) - v2{-1, 0}) < 1.e-12);
    Assert(Length(ShipForward(-Pi64 / 2) - v2{1, 0}) < 1.e-12);
    Assert(Length(ShipForward(Pi64) - v2{0, -1}) < 1.e-12);

    // Gravity pulls inward during a tangential burn. Check both Verlet half steps.
    spacecraft Ship = {Earth.Position + v2{7000, 0}, {0, 7.5}, 0, 0};
    spacecraft Coast = Ship;
    IntegrateFlight(Earth, &Coast, Dt, integrator::VelocityVerlet);
    IntegrateFlight(Earth, &Ship, Dt, integrator::VelocityVerlet, ShipForward(Ship.Rotation) * A);
    Assert(Ship.Velocity.X < 0 && Ship.Position.X < Earth.Position.X + 7000);
    Assert(fabs(Ship.Position.Y - Coast.Position.Y - 0.5 * A * Dt * Dt) < 1.e-10);
    Assert(fabs(Ship.Velocity.Y - Coast.Velocity.Y - A * Dt) < 1.e-10);
}

internal void
TestThrustControls()
{
    // Starting with an upward velocity and a right-facing nose, W must push right.
    constexpr real64 Dt = 1.0 / 120.0;
    game_memory Memory = {};
    game_state State = {};
    game_input Input = {};
    auto &Keys = Input.Controllers[0];
    Keys.IsConnected = true;
    Keys.ActionUp.EndedDown = true;
    spacecraft &Ship = State.Ship;
    Ship = {Earth.Position + v2{7000, 0}, {0, 7.5}, -Pi64 / 2, 0};
    engine_burn Burn = PlanBurn(FuelRemaining(&State), MaxThrustN, Dt);
    spacecraft Expected = Ship;
    if(Burn.Seconds > 0) StepFlight(Earth, &Expected, Burn.Seconds, {Burn.AccelKmS2, 0});
    if(Dt > Burn.Seconds) StepFlight(Earth, &Expected, Dt - Burn.Seconds);
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(Length(Ship.Velocity - Expected.Velocity) < 1.e-10);
    Assert(State.FuelUsedKg == Burn.FuelKg);
    Assert(State.ThrustN == (FuelRemaining(&State)>0 ? MaxThrustN : 0));

    // No velocity is required to define reverse thrust in free flight.
    Ship.Velocity = {};
    Expected = Ship;
    Keys.ActionUp = {};
    Keys.ActionDown.EndedDown = true;
    Burn = PlanBurn(FuelRemaining(&State), -MaxThrustN, Dt);
    if(Burn.Seconds > 0) StepFlight(Earth, &Expected, Burn.Seconds, {Burn.AccelKmS2, 0});
    if(Dt > Burn.Seconds) StepFlight(Earth, &Expected, Dt - Burn.Seconds);
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(Length(Ship.Velocity - Expected.Velocity) < 1.e-10);
    Assert(State.ThrustN == (FuelRemaining(&State)>0 ? -MaxThrustN : 0));
    State.FuelUsedKg = FuelCapacityKg;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.ThrustN == 0);
}

internal void
TestFuelConsumption()
{
    // Choose a test thrust that consumes exactly 1 kg/s.
    real64 Thrust = SpecificImpulseSeconds * StandardGravityMS2;
    engine_burn Full = PlanBurn(10, Thrust, 1);
    engine_burn Reverse = PlanBurn(10, -Thrust, 1);
    Assert(Full.FuelKg == 1 && Reverse.FuelKg == Full.FuelKg);
    Assert(Reverse.AccelKmS2 == -Full.AccelKmS2);
    Assert(PlanBurn(9, Thrust, 1).AccelKmS2 > Full.AccelKmS2);
    engine_burn Last = PlanBurn(0.25, Thrust, 1);
    Assert(Last.FuelKg == 0.25 && Last.Seconds == 0.25);
    Assert(PlanBurn(0, Thrust, 1).Seconds == 0 && PlanBurn(10, 0, 1).FuelKg == 0);
}

internal void
TestRemainingDeltaV()
{
    // Fixed mass ratios keep the tests independent of the configured tank size.
    real64 Full = RemainingDeltaVMS(DryMassKg * (2.0 / 3.0));
    real64 Half = RemainingDeltaVMS(DryMassKg * (1.0 / 3.0));
    Assert(fabs(Full / ExhaustVelocityMS - log(5.0 / 3.0)) < 1.e-12);
    Assert(fabs(Half / ExhaustVelocityMS - log(4.0 / 3.0)) < 1.e-12);
    Assert(Half < Full && Half > 0.5 * Full);
    Assert(RemainingDeltaVMS(0) == 0 && RemainingDeltaVMS(-1) == 0);
    Assert(RemainingDeltaVMS(DryMassKg * 1.e-16) > 0);
}

internal void
TestTimeWarp()
{
    game_input Input = {};
    auto &Keys = Input.Controllers[0];
    auto &Pad = Input.Controllers[1];
    Keys.IsConnected = Pad.IsConnected = true;
    Assert(FlightTimeScale(&Input) == 1);
    Pad.ActionRight.EndedDown = true;
    Assert(FlightTimeScale(&Input) == 1000);
    Pad.ActionUp.EndedDown = true;
    Assert(FlightTimeScale(&Input) == 10000);
    Pad = {};

    Input.WarpKeys = 1;
    Assert(FlightTimeScale(&Input) == 5000);
    Input.WarpKeys = 2;
    Assert(FlightTimeScale(&Input) == 10000);
    Input.WarpKeys = 4;
    Assert(FlightTimeScale(&Input) == 100000);
    Input.WarpKeys = 7;
    Assert(FlightTimeScale(&Input) == KeyboardWarp[2]);
    // One top-speed update must match the equivalent coasting updates at 200x.
    game_memory Memory = {};
    constexpr real64 Dt = 1.0 / 120.0;
    game_state Fast = {};
    Fast.Ship = {Earth.Position + v2{7000, 0}, {0, sqrt(Earth.Mu / 7000)}, 0, 0};
    game_state Slow = Fast;
    Input.WarpKeys = 4;
    UpdateFlight(Earth, &Fast, &Input, Dt, &Memory);
    Input.WarpKeys = 0;
    Keys.MoveUp.EndedDown = true;
    for(int I = 0; I < KeyboardWarp[2] / 200; ++I)
        UpdateFlight(Earth, &Slow, &Input, Dt, &Memory);
    Assert(fabs(Fast.SimulationSeconds - KeyboardWarp[2] * Dt) < 1.e-9);
    Assert(fabs(Fast.SimulationSeconds - Slow.SimulationSeconds) < 1.e-8);
    Assert(Length(Fast.Ship.Position - Slow.Ship.Position) < 1.e-8);
    Assert(Length(Fast.Ship.Velocity - Slow.Ship.Velocity) < 1.e-10);
    Assert(Fast.Trail.Count == Slow.Trail.Count && Fast.Trail.Count > 1);
    Assert(Fast.FuelUsedKg == 0 && Slow.FuelUsedKg == 0);

    // A burn overrides the held warp key. A reset also restarts the lunar clock.
    if constexpr(MaxThrustN > 0 && FuelCapacityKg > 0)
    {
        Keys.ActionUp.EndedDown = true;
        UpdateFlight(Earth, &Fast, &Input, Dt, &Memory);
        Assert(fabs(Fast.SimulationSeconds - (KeyboardWarp[2] + 1) * Dt) < 1.e-9);
    }
    Keys.MoveDown = {1, true};
    UpdateFlight(Earth, &Fast, &Input, Dt, &Memory);
    Assert(Fast.SimulationSeconds == 0);
}

internal void
TestSolarOrbit()
{
    Assert(Registry.Links[SolarIndex(EarthIndex) - 1].Parent == SolarIndex(SunIndex));
    Assert(Registry.Links[SolarIndex(MoonIndex) - 1].Parent == SolarIndex(EarthIndex));
    real64 Year = EarthOrbit.PeriodSeconds;
    Assert(Year > 365 * 86400.0 && Year < 366 * 86400.0);
    for(int I = 0; I < BodyCount; ++I)
        Assert(FlightIndex(SolarIndex(I)) == I);
    for(int I = 0; I <= 4; ++I)
    {
        real64 Time = Year * I / 4;
        celestial_system Solar = Registry.At(Time);
        celestial_system Flight = SystemAtTime(Time);
        const celestial_body &Sun = Flight.Bodies[SunIndex];
        const celestial_body &Planet = Solar.Bodies[SolarIndex(EarthIndex)];
        Assert(Length(Solar.Bodies[0].Position) == 0);
        Assert(Length(Flight.Bodies[EarthIndex].Position) == 0);
        Assert(Length(Planet.Position + Sun.Position) < 1.e-6);
        Assert(Length(Planet.Velocity + Sun.Velocity) < 1.e-10);
        Assert(Length(Flight.Sources().Tide({}, {})) == 0);
        Assert(LocalBody(Flight, {320000, 0}) == EarthIndex);
        Assert(LocalBody(Flight, Sun.Position) == SunIndex);
        if(I % 2 == 0)
        {
            real64 Expected = EarthOrbit.SemiMajorKm * (1 + (I == 2 ? 1 : -1) * EarthOrbit.Eccentricity);
            Assert(fabs(Length(Planet.Position) - Expected) < 1.e-5);
        }
    }
    const celestial_body &Sun = EpochSystem.Bodies[SunIndex];
    spacecraft Ship = {Sun.Position + v2{Sun.RadiusKm + 10, 0}, Sun.Velocity + v2{-20, 0}};
    flight_cursor Cursor({true, 0});
    bool Flying = Cursor.Advance(Earth, &Ship, 1);
    Assert(!Flying && fabs(Cursor.Elapsed - 0.5) < 0.01);
}

internal void
TestLunarOrbit()
{
    auto MoonAt = [](real64 T) { return SystemAtTime(T).Bodies[MoonIndex]; };
    real64 Period = LunarOrbit.PeriodSeconds;
    celestial_body Start = MoonAt(0);
    Assert(Length(Start.Position - v2{LunarOrbit.SemiMajorKm, 0}) < 1.e-7 && Start.Velocity.Y > 0);
    Assert(Length(MoonAt(1000 * Period).Position - Start.Position) < 1.e-5);

    real64 PerigeeTime = Period * (1 - LunarOrbit.MeanAnomalyAtEpoch / (2 * Pi64));
    celestial_body Perigee = MoonAt(PerigeeTime), Apogee = MoonAt(PerigeeTime + 0.5 * Period);
    real64 A = LunarOrbit.SemiMajorKm, e = LunarOrbit.Eccentricity;
    Assert(fabs(Length(Perigee.Position - Earth.Position) - A * (1 - e)) < 1.e-7);
    Assert(fabs(Length(Apogee.Position - Earth.Position) - A * (1 + e)) < 1.e-7);
    Assert(Length(Perigee.Velocity) > Length(Apogee.Velocity));
    Assert(fabs(Dot(Perigee.Position - Earth.Position, Perigee.Velocity)) < 1.e-6);

    // Check the analytic velocity against a two-second position difference.
    real64 T = 0.3 * Period;
    v2 Velocity = (MoonAt(T + 1).Position - MoonAt(T - 1).Position) * 0.5;
    Assert(Length(Velocity - MoonAt(T).Velocity) < 1.e-7);
}

internal void
TestBodyRegistry()
{
    constexpr body_definition Root = {"ROOT", nullptr, 100, 990, 0, {}};
    constexpr body_definition InvalidName[] = {Root, Root};
    constexpr body_definition Unknown[] = {Root, {"A", "B", 1, 1, 0, {200}}};
    constexpr body_definition Cycle[] = {Root, {"A", "A", 1, 1, 0, {200}}};
    constexpr body_definition InvalidMu[] = {Root, {"A", "ROOT", 1, -1, 0, {200}}};
    constexpr body_definition Open[] = {Root, {"A", "ROOT", 1, 1, 0, {200, 1}}};
    constexpr body_definition Impact[] = {Root, {"A", "ROOT", 1, 1, 0, {200, 0.5}}};
    static_assert(ValidateBodies(InvalidName) == config_error::Name);
    static_assert(ValidateBodies(Unknown) == config_error::Parent);
    static_assert(ValidateBodies(Cycle) == config_error::Parent);
    static_assert(ValidateBodies(InvalidMu) == config_error::Physical);
    static_assert(ValidateBodies(Open) == config_error::Orbit);
    static_assert(ValidateBodies(Impact) == config_error::Surface);

    constexpr body_definition Rows[] = {Root, {"A", "ROOT", 1, 10, 0, {1000}}};
    static_assert(ValidateBodies(Rows) == config_error::None);
    const auto TestSystem = RegisterBodies(Rows);
    Assert(fabs(TestSystem.Links[0].Orbit.PeriodSeconds - 2000 * Pi64) < 1.e-9);
    Assert(Length(TestSystem.At(500 * Pi64).Bodies[1].Position - v2{0, 1000}) < 1.e-8);
}

internal void
TestMultiBodyFlight()
{
    // Independent fixture: a planet and its satellite orbit a fixed root.
    constexpr body_definition Rows[] = {
        {"EARTH", nullptr, SystemConfig[SolarIndex(EarthIndex)].RadiusKm, SystemConfig[SolarIndex(EarthIndex)].Mu, 0x2988D8, {}},
        {"PLANET", "EARTH", 1737.4, 4902.8, 0, {40000, 0, 80000, 0, 0}},
        {"SATELLITE", "PLANET", 10, 50, 0, {4000, 0, 8000, 0, 0}},
    };
    static_assert(ValidateBodies(Rows) == config_error::None);
    const auto TestSystem = RegisterBodies(Rows);
    auto Start = TestSystem.Epoch;
    Assert(Start.DominantBody({7000, 0}) == 0);
    Assert(Start.DominantBody({42000, 0}) == 1);
    Assert(Start.DominantBody({44100, 0}) == 2);
    for(int Origin = 0; Origin < 3; ++Origin)
    {
        uint8 Target = 0;
        for(int I = 0; I < 3; ++I)
        {
            if(I == Origin) continue;
            Target = NextTarget(Target, Origin, 3);
            Assert(TargetIndex(Target) == I);
        }
        Assert(NextTarget(Target, Origin, 3) == 0);
    }
    auto End = TestSystem.At(2000);
    Assert(TestSystem.Links[1].Parent == 1 && TestSystem.OverviewHeightKm > 88000);
    Assert(Length(Start.Bodies[2].Position - v2{44000, 0}) < 1.e-9);
    Assert(Length(End.Bodies[2].Position - End.Bodies[1].Position - v2{0, 4000}) < 1.e-8);
    Assert(Length(End.Bodies[2].Velocity - End.Bodies[1].Velocity - v2{-Pi64, 0}) < 1.e-10);

    auto Expected = [](const body_snapshot<3> &System, v2 P)
    {
        v2 Sum = GravityAt(Earth, P);
        for(int I = 1; I < 3; ++I)
            Sum = Sum + GravityAt(System.Bodies[I], P) - GravityAt(System.Bodies[I], Earth.Position);
        return Sum;
    };
    spacecraft Ship = {{44100, 0}, {0, 1}};
    Assert(Start.Sources().LimitStep(Ship.Position, Ship.Velocity, 100) < 1);
    Assert(Length(Start.Sources().Tide(Earth.Position, Earth.Position)) == 0);
    End = TestSystem.At(1);
    v2 First = Expected(Start, Ship.Position);
    v2 Initial = Ship.Velocity;
    bool Flying = StepFlight(Earth, &Ship, 1, {}, {Start.Sources(), End.Sources()});
    Assert(Flying);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
        Assert(Length(Ship.Velocity - Initial - (First + Expected(End, Ship.Position)) * 0.5) < 1.e-12);

    // With explicit periods, changing a satellite's GM must affect the
    // spacecraft without perturbing any prescribed orbit, including its own.
    body_definition Stronger[] = {Rows[0], Rows[1], Rows[2]};
    Stronger[2].Mu *= 2;
    const auto Alternate = RegisterBodies(Stronger);
    const auto Later = Alternate.At(2000);
    const auto Original = TestSystem.At(2000);
    for(int I = 0; I < ArrayCount(Rows); ++I)
    {
        Assert(Length(Later.Bodies[I].Position - Original.Bodies[I].Position) < 1.e-9);
        Assert(Length(Later.Bodies[I].Velocity - Original.Bodies[I].Velocity) < 1.e-12);
    }
    const auto Next = Alternate.At(1);
    spacecraft OtherShip = {{44100, 0}, Initial};
    Flying = StepFlight(Earth, &OtherShip, 1, {}, {Alternate.Epoch.Sources(), Next.Sources()});
    Assert(Flying && OtherShip.Velocity.X < Ship.Velocity.X);

    // Both disks are crossed in a tick. The last listed body is hit first.
    for(auto &Body : Start.Bodies) Body.Mu = 0;
    End = Start;
    End.Bodies[2].Position.X -= 1000;
    Ship = {{45000, 0}, {-10000, 0}};
    body_contact Hit;
    Flying = StepFlight(Start.Bodies[0], &Ship, 1, {}, {Start.Sources(), End.Sources()}, &Hit);
    Assert(!Flying && Hit.Index == 2 && fabs(Hit.Fraction - 0.11) < 1.e-10);
    Assert(fabs(Ship.Position.X - 43900) < 1.e-8);
    Ship = {{-8000, 0}, {16000, 0}};
    Flying = StepFlight(Start.Bodies[0], &Ship, 1, {}, {}, &Hit);
    Assert(!Flying && Hit.Index == 0 && fabs(Ship.Position.X + Earth.RadiusKm) < 1.e-8);
}

internal void
TestLunarGravity()
{
    celestial_body Moon = SystemAtTime(0).Bodies[MoonIndex];
    Assert(Length(ThirdBodyAcceleration(Moon, Earth.Position, Earth.Position)) == 0);
    v2 NearSide = Earth.Position + v2{7000, 0};
    v2 FarSide = Earth.Position - v2{7000, 0};
    Assert(ThirdBodyAcceleration(Moon, Earth.Position, NearSide).X > 0);
    Assert(ThirdBodyAcceleration(Moon, Earth.Position, FarSide).X < 0);
    v2 AtCenter = ThirdBodyAcceleration(Moon, Earth.Position, Moon.Position);
    Assert(Length(AtCenter + GravityAt(Moon, Earth.Position)) < 1.e-15);

    // Use an off-axis lunar pass so using the start position for both
    // Verlet kicks, or sampling the Moon at epoch, would fail this test.
    game_memory Memory = {};
    game_input Input = {};
    game_state State = {};
    State.SimulationSeconds = LunarOrbit.PeriodSeconds * 0.25;
    Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship = {Moon.Position + v2{2500, 0}, Moon.Velocity + v2{0, 1.4}};
    auto ExpectedGravity = [](real64 Seconds, v2 P)
    {
        celestial_system System = SystemAtTime(Seconds);
        v2 Sum = GravityAt(Earth, P);
        for(int I = 1; I < BodyCount; ++I)
        {
            const celestial_body &Source = System.Bodies[I];
            Sum = Sum + GravityAt(Source, P) - GravityAt(Source, Earth.Position);
        }
        return Sum;
    };
    constexpr real64 Dt = 1.0 / 120;
    constexpr real64 Step = 200 * Dt;
    Input.Controllers[0].IsConnected = true;
    Input.Controllers[0].MoveUp.EndedDown = true;
    v2 Initial = State.Ship.Velocity;
    v2 First = ExpectedGravity(State.SimulationSeconds, State.Ship.Position);
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.Ship.Velocity.X < Initial.X - 0.001);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        v2 Last = ExpectedGravity(State.SimulationSeconds, State.Ship.Position);
        Assert(Length(State.Ship.Velocity - (Initial + (First + Last) * (0.5 * Step))) < 1.e-12);
    }
}

extern "C" __declspec(dllexport) GAME_UPDATE(GameUpdate);

internal void
TestRegisteredFrames()
{
    game_state State = {};
    State.Ship = MakeInitialShip(Earth);
    game_memory Memory = {};
    game_input Input = {};
    Memory.IsInitialized = true;
    Memory.PermanentStorage = &State;
    auto PressY = [&]() {
        Input.Maneuver.ToggleFrame = CycleMapFrame;
        GameUpdate(&Memory, &Input, 1.0f / 120);
        Input.Maneuver.ToggleFrame = 0;
    };
    ResetCamera(Earth, &State.Camera);
    PressY(); // Earth alone must not lock automatic selection.
    Assert(!State.DisplayFrame && State.Camera.BodyIndex == EarthIndex);
    Input.WheelSteps = -20; // Zoom out five powers of two to include the Moon.
    GameUpdate(&Memory, &Input, 1.0f / 120);
    Input.WheelSteps = 0;
    real64 PairHeight = State.Camera.ViewHeightKm;
    PressY();
    Assert(FrameIndex(&State) == MoonIndex && State.Camera.ViewHeightKm == PairHeight);
    PressY(); // Skip the rest of the solar system and wrap around to Earth.
    Assert(FrameIndex(&State) == EarthIndex && State.Camera.ViewHeightKm == PairHeight);

    // A free camera with the Moon's limb just inside the edge must stay put.
    constexpr real64 HalfWidth = 18000.0 * GameViewWidth / GameViewHeight;
    v2 Center = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex].Position - v2{HalfWidth + 1, 0};
    State.Camera = {Center, 36000, CameraFree, 0};
    PressY();
    Assert(State.DisplayFrame == EarthIndex + 1 && State.Camera.Mode == CameraFree);
    Assert(Length(State.Camera.WorldCenter - Center) == 0 && State.Trail.Count > 0);
    Input.MouseDrag.X = -2 / State.Camera.ViewHeightKm;
    GameUpdate(&Memory, &Input, 1.0f / 120);
    Input.MouseDrag = {};
    PressY();
    Assert(FrameIndex(&State) == MoonIndex && State.Camera.BodyIndex == MoonIndex);
    Assert(State.Camera.ViewHeightKm == 36000 && State.Trail.Count == 0);

    // The cockpit can see the Moon even with the map zoomed in on Earth.
    State = {};
    State.Ship = MakeInitialShip(Earth);
    State.Ship.Rotation = -Pi64/2;
    ResetCamera(Earth, &State.Camera);
    Input.Maneuver.ToggleFrame = CycleCockpitFrame;
    GameUpdate(&Memory, &Input, 1.0f / 120);
    Assert(FrameIndex(&State) == MoonIndex);
    State.Ship.Rotation = Pi64/2;
    GameUpdate(&Memory, &Input, 1.0f / 120);
    Assert(FrameIndex(&State) == EarthIndex);

    // Restore the overview before each selection so every registered body is eligible.
    for(int I = 1; I <= BodyCount; ++I)
    {
        FrameCelestialBodies(SystemAtTime(State.SimulationSeconds), &State.Camera, true, false);
        real64 Height = State.Camera.ViewHeightKm;
        PressY();
        Assert(FrameIndex(&State) == I % BodyCount);
        Assert(State.Camera.Mode == CameraBody && State.Camera.BodyIndex == (uint32)(I % BodyCount));
        Assert(State.Camera.ViewHeightKm == Height);
        Assert(Length(State.Camera.WorldCenter - SystemAtTime(State.SimulationSeconds).Bodies[I % BodyCount].Position) == 0);
        GameUpdate(&Memory, &Input, 1.0f / 120);
        celestial_system System = SystemAtTime(State.SimulationSeconds);
        const celestial_body &Anchor = System.Bodies[FrameIndex(&State)];
        Assert(Anchor.Index == I % BodyCount);
        Assert(State.Camera.ViewHeightKm == Height && Length(State.Camera.WorldCenter - Anchor.Position) == 0);
        flight_prediction Path;
        PredictFlight(Earth, &Path, State.Ship, 0, FlightEpoch(&State), Anchor.Index ? &Anchor : nullptr);
        Assert(Path.Count > 0);
        real64 Dt = Path.Times[0];
        spacecraft Ship = State.Ship;
        flight_cursor Cursor(FlightEpoch(&State));
        bool Flying = Cursor.Advance(Earth, &Ship, Dt);
        v2 Projected = Anchor.Position + (Ship.Position - Cursor.System.Bodies[Anchor.Index].Position);
        Assert(Flying && Length(Projected - Path.Points[0]) < 1.e-7);
    }
}

internal void
TestMoonFrame()
{
    game_state State = {};
    State.Target = TargetCode(MoonIndex);
    State.SimulationSeconds = 123456;
    celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    real64 R = Moon.RadiusKm + 500;
    State.Ship = {Moon.Position + v2{R, 0}, Moon.Velocity + v2{0, sqrt(Moon.Mu / R)}};
    Assert(FrameIndex(&State) == MoonIndex);
    flight_prediction Path;
    real64 Period = MeasureOrbit(Moon, State.Ship).PeriodSeconds;
    PredictFlight(Earth, &Path, State.Ship, Period / 4, FlightEpoch(&State), &Moon);
    Assert(Path.ReachedNode && !Path.Impact && fabs(Path.Duration() - Period) < 0.001);
    // Additional satellites perturb both the orbital period and the apsides.
    auto FineCoast = [&](real64 Seconds)
    {
        flight_cursor Fine(FlightEpoch(&State));
        spacecraft Expected = State.Ship;
        for(int I = 0; I < 8192; ++I)
        {
            bool Flying = Fine.Advance(Earth, &Expected, Seconds / 8192);
            Assert(Flying);
        }
        return Expected.Position - Fine.System.Bodies[MoonIndex].Position;
    };
    if constexpr(BodyCount == 3)
    {
        Assert(Length(Path.Points[Path.Count - 1] - State.Ship.Position) < 5);
    }
    else
    {
        Assert(Length(Path.Points[Path.Count - 1] - Moon.Position - FineCoast(Period)) < 1);
    }
    celestial_body Future = SystemAtTime(State.SimulationSeconds + Period / 4).Bodies[MoonIndex];
    Assert(Length(Path.AtNode.Position - Future.Position - v2{0, R}) < 2);
    maneuver_node Node = {Period / 4, 10};
    Node.ReferenceIndex = MoonIndex;
    maneuver_preview Plan = PreviewNode(Earth, Path, Node, FuelCapacityKg, FlightEpoch(&State));
    Assert(Plan.Valid && Plan.Direction.X < -0.999 && Plan.Orbit.Bound);
    State.Camera.WorldCenter = Moon.Position;
    State.Camera.ViewHeightKm = 9000;
    maneuver_input Click = {};
    Click.Width = 1920;
    Click.Height = 1080;
    Click.Click = WorldToScreen(MakeCamera(Moon.Position, Click.Width, Click.Height, 9000),
                                Moon.Position + v2{0, R});
    EditManeuver(Earth, &State.Node, &State, Click);
    Assert(State.Node.ReferenceIndex && fabs(State.Node.Seconds - Period / 4) < 2);
    game_memory Memory = {};
    game_input Switch = {};
    State.Camera.ViewHeightKm = 1234567; // Include Earth while editing the lunar node.
    Switch.Maneuver.ToggleFrame = CycleMapFrame;
    game_state Control = State;
    game_input Idle = {};
    UpdateFlight(Earth, &Control, &Idle, 1.0 / 120, &Memory);
    UpdateFlight(Earth, &State, &Switch, 1.0 / 120, &Memory);
    Assert(FrameIndex(&State) == EarthIndex && State.Target == TargetCode(MoonIndex));
    Assert(State.Node.ReferenceIndex && State.Node.Seconds == Control.Node.Seconds);
    Assert(Length(State.Ship.Position - Control.Ship.Position) == 0 &&
           Length(State.Ship.Velocity - Control.Ship.Velocity) == 0);
    ArmManeuver(Earth, &State);
    Assert(State.Node.Automatic() && State.Node.Original.Direction.X < -0.999);
    Switch.Maneuver.ToggleFrame = AutoFrame;
    UpdateFlight(Earth, &State, &Switch, 1.0 / 120, &Memory);
    Assert(FrameIndex(&State) == MoonIndex && State.Node.Automatic());
    State.DisplayFrame = 0;
    Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship.Position = Moon.Position + v2{R, 0};
    State.Ship.Velocity = Moon.Velocity + v2{0, sqrt(1.1 * Moon.Mu / R)};
    PredictFlight(Earth, &Path, State.Ship, 0, FlightEpoch(&State), &Moon);
    Assert(Path.Ap.Visible && Path.SecondsToAp > 0);
    if constexpr(BodyCount == 3)
    {
        Assert(fabs(Length(Path.Ap.Position - Moon.Position) - R * 1.1 / 0.9) < 3);
    }
    else
    {
        Assert(Length(Path.Ap.Position - Moon.Position - FineCoast(Path.SecondsToAp)) < 1);
    }
    State.Target = 0;
    Assert(FrameIndex(&State) == MoonIndex);
}

internal void
TestTransferWorker()
{
    // Exercise publication independently of worker scheduling and machine speed.
    transfer_worker Job;
    game_state State = {};
    State.Target = TargetCode(MoonIndex);
    maneuver_input Controls = {};
    auto Prepare = [&]()
    {
        Job.Start(State, false);
        Job.Queued = false;
        Job.Result = {150, 100};
        Job.Result.DeltaVMode = delta_v_mode::Transfer;
        Job.Ready = true;
    };
    Prepare();
    State.SimulationSeconds += 0.25;
    Job.Poll(&State, &Controls);
    Assert(State.Node.Seconds == 149.75 && !Controls.Execute && !Job.Pending);
    State.Node = {};
    Prepare();
    State.ArrivalSetting = 800;
    Job.Poll(&State, &Controls);
    Assert(!State.Node.Visible());
    Prepare();
    Job.Cancel();
    Job.Poll(&State, &Controls);
    Assert(!Job.Pending && !State.Node.Visible());
    Prepare();
    Job.Ready = false;
    Controls.Execute = true;
    Job.Poll(&State, &Controls);
    Assert(!Controls.Execute && Job.Pending && !State.Node.Visible());
    Job.Ready = true;
    Job.Poll(&State, &Controls);
    Assert(Controls.Execute && State.Node.Visible() && !Job.Pending);
}

internal void
TestTransferSearch()
{
    constexpr body_definition Rows[] = {
        {"ROOT", nullptr, 6000, 400000, 0, {}},
        {"A", "ROOT", 1000, 2000, 0, {300000, 0.02}},
        {"B", "ROOT", 500, 400, 0, {200000, 0.01}},
        {"C", "A", 10, 1, 0, {5000, 0.1}},
        {"D", "B", 10, 1, 0, {6000, 0.1}},
        {"E", "D", 1, 0.01, 0, {100, 0.1}},
    };
    static_assert(ValidateBodies(Rows) == config_error::None);
    auto Test = RegisterBodies(Rows);
    Assert(TransferKind(Test, 0, 1) == transfer_kind::Outbound);
    Assert(TransferKind(Test, 1, 0) == transfer_kind::Inbound);
    Assert(TransferKind(Test, 1, 3) == transfer_kind::Outbound);
    Assert(TransferKind(Test, 0, 3) == transfer_kind::Unsupported);
    Assert(TransferKind(Test, 3, 2) == transfer_kind::Unsupported);
    Assert(TransferKind(Test, 2, 2) == transfer_kind::Unsupported);
    Assert(NextLeg(Test, 3, 5, 900).Destination == 1);
    Assert(NextLeg(Test, 1, 5, 900).Destination == 2);
    Assert(NextLeg(Test, 2, 5, 900).Destination == 4);
    for(int From = 0; From < ArrayCount(Rows); ++From)
    for(int Goal = 0; Goal < ArrayCount(Rows); ++Goal)
    {
        int At = From;
        for(int I = 0; At != Goal && I < ArrayCount(Rows); ++I)
        {
            transfer_route Leg = NextLeg(Test, At, Goal, 900);
            Assert(TransferKind(Test, At, Leg.Destination) != transfer_kind::Unsupported);
            Assert(Leg.AltitudeKm == (Leg.Destination == Goal ? 900 : 500));
            At = Leg.Destination;
        }
        Assert(At == Goal);
    }
    departure_search Out = DepartureSearch(Test, {0, 1, 500});
    departure_search Back = DepartureSearch(Test, {1, 0, 500});
    departure_search Across = DepartureSearch(Test, {1, 2, 500});
    Assert(Out.Seeds[0] > 306000 && Back.Seeds[0] > 0);
    Assert(Across.Kind == transfer_kind::Sibling && Across.Count > 1);
    Assert(fabs(Across.Seeds[1] - sqrt(400000.0 / 300000)) < 1.e-12);

    int Calls = 0;
    SearchDepartureWindows(6000, 2, [&](real64 Begin, real64 End, int Attempt)
    {
        ++Calls;
        Assert(Begin == 120 && End == 6000 && Attempt == 0);
        return true;
    });
    Assert(Calls == 1);
    Calls = 0;
    SearchDepartureWindows(6000, 2, [&](real64 Begin, real64 End, int Attempt)
    {
        Assert(Begin == fmax(120, Calls * 6000) && End == (Calls + 1) * 6000 && Attempt == 0);
        ++Calls;
        return Begin == 6000;
    });
    Assert(Calls == DepartureWindows);
    Calls = 0;
    SearchDepartureWindows(MaxPredictionSeconds * 0.75, 2, [&](real64 Begin, real64 End, int Attempt)
    {
        Assert(Begin < End && End <= MaxPredictionSeconds && Attempt == Calls / 2);
        ++Calls;
        return false;
    });
    Assert(Calls == 4);

    // Non-monotonic lookups must agree with an independent coast.
    game_state State = {};
    State.Ship = MakeInitialShip(Earth, true);
    parking_coast Cached;
    Cached.Begin(&State, 6000 * DepartureWindows);
    real64 Times[] = {3000.5, 240.75, 17999.5, 6000.0, 12100.25, 3000.5};
    for(real64 T : Times)
    {
        spacecraft Actual = {}, Expected = State.Ship;
        bool Valid = Cached.Sample(T, &Actual);
        flight_cursor Cursor(FlightEpoch(&State));
        for(real64 Left = T; Left > 0; Left -= parking_coast::Step)
            Valid = Valid && Cursor.Advance(Earth, &Expected, fmin(Left, parking_coast::Step));
        Assert(Valid && Length(Actual.Position - Expected.Position) < 1.e-6);
    }
}

internal void
TestPlanetTransfers()
{
    game_state State = {};
    State.Ship = MakeInitialShip(Earth, true);
    State.ArrivalSetting = 750;
    Assert(!IsPlanet(MoonIndex) && !IsPlanet(SunIndex) && IsPlanet(EarthIndex));
    auto CheckPlanet = [&](const char *Name, real64 Days)
    {
        int Solar = BodyIndexByName(SystemConfig, BodyCount, Name);
        Assert(Solar > 0);
        int Dest = FlightIndex(Solar);
        const body_orbit &Orbit = Registry.Links[Solar - 1].Orbit;
        // Fixed two-body periods differ slightly from observed sidereal periods.
        Assert(fabs(Orbit.PeriodSeconds / PlanetDay - Days) < (Days < 1000 ? 0.1 : Days * 0.002));
        Assert(Length(Registry.At(Orbit.PeriodSeconds).Bodies[Solar].Position -
                      Registry.Epoch.Bodies[Solar].Position) < 0.001);
        celestial_body Body = EpochSystem.Bodies[Dest];
        v2 Probe = Body.Position + v2{Body.RadiusKm + 500, 0};
        real64 Expected = Body.Mu / ((Body.RadiusKm + 500) * (Body.RadiusKm + 500));
        celestial_system Without = EpochSystem;
        Without.Bodies[Dest].Mu = 0;
        v2 Contribution = EpochSystem.Sources().Tide({}, Probe) - Without.Sources().Tide({}, Probe);
        Assert(fabs(Contribution.X + Expected) < Expected * 1.e-6);
        State.DepartureIndex = EarthIndex;
        State.Target = TargetCode(Dest);
        Assert(PlanetTransfer(Route(&State)) && FrameIndex(&State) == SunIndex);
        Assert(BuildItinerary(&State).Count == 1);
        camera_state View = {};
        FrameSolarTransfer(EpochSystem, &View, Route(&State));
        camera_2d Map = MakeCamera(View.WorldCenter, GameViewWidth, GameViewHeight, View.ViewHeightKm);
        Assert(InCameraView(Map, Body.Position) && InCameraView(Map, Earth.Position));
        real64 Axis = (EarthOrbit.SemiMajorKm + Orbit.SemiMajorKm) * 0.5;
        real64 Duration = Days < 1000 ? 250 * PlanetDay :
                          Pi64 * Axis * sqrt(Axis / EpochSystem.Bodies[SunIndex].Mu);
        celestial_system Future = Registry.At(Duration);
        int Home = SolarIndex(EarthIndex);
        Assert(PlanetSeed(Registry.Epoch.Bodies[Home], Future.Bodies[Solar], Duration).Cost > 0);
        Assert(PlanetSeed(Registry.Epoch.Bodies[Solar], Future.Bodies[Home], Duration).Cost > 0);
        State.DepartureIndex = MoonIndex;
        flight_plan Plan = BuildItinerary(&State);
        Assert(Plan.Count == 2 && Plan.Legs[0].Trip.Destination == EarthIndex);
        Assert(Plan.Legs[0].Trip.AltitudeKm == 500 && !PlanetTransfer(Plan.Legs[0].Trip));
        Assert(PlanetTransfer(Plan.Legs[1].Trip) && Plan.Legs[1].Trip.Destination == Dest);
        Assert(Plan.Legs[1].Trip.AltitudeKm == 750);
    };
    CheckPlanet("MARS", 686.98);
    CheckPlanet("VENUS", 224.70);
    CheckPlanet("MERCURY", 87.969);
    CheckPlanet("JUPITER", 4332.59);
    CheckPlanet("SATURN", 10759.22);
    CheckPlanet("URANUS", 30688.5);
    CheckPlanet("NEPTUNE", 60182.0);
}

internal void
TestSolarDestination()
{
    game_state State = {};
    game_input Input = {};
    game_memory Memory = {};
    State.Ship = MakeInitialShip(Earth, true);
    State.Target = TargetCode(SunIndex - 1);
    State.ArrivalSetting = 1200;
    Input.Maneuver.TargetAction = CycleTarget;
    auto Tick = [&]() { UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory); };
    Tick();
    Assert(SolarGoal(&State) && Route(&State).Destination == SunIndex);
    Assert(fabs(Route(&State).TargetRadius() / AU - 0.8) < 1.e-12);
    Input.Maneuver = {};
    Input.Maneuver.AltitudeStepKm = -10000;
    Tick();
    Assert(State.ArrivalSetting == 5000);
    Input.Maneuver.AltitudeStepKm = 12000;
    Tick();
    Assert(State.ArrivalSetting == 15000);
    State.DepartureIndex = MoonIndex;
    Assert(Route(&State).Destination == EarthIndex && Route(&State).AltitudeKm == 500);
    flight_plan RoutePreview = BuildItinerary(&State);
    Assert(RoutePreview.Count == 2 && RoutePreview.Legs[0].Trip.Origin == MoonIndex);
    Assert(RoutePreview.Legs[0].Trip.Destination == EarthIndex && RoutePreview.Legs[0].Trip.AltitudeKm == 500);
    Assert(RoutePreview.Legs[1].Trip.Origin == EarthIndex && RoutePreview.Legs[1].Trip.Destination == SunIndex);
    Assert(fabs(RoutePreview.Legs[1].Trip.TargetRadius() / AU - 1.5) < 1.e-12);
    game_state Forecast = State;
    planned_leg Stop = RoutePreview.Legs[0];
    Stop.Seconds = 42000;
    ForecastStop(&Forecast, Stop, 80, {3000, {Stop.Trip.TargetRadius(), 0}, {0, -11}});
    Assert(Forecast.SimulationSeconds == State.SimulationSeconds + Stop.Seconds);
    Assert(Forecast.DepartureIndex == EarthIndex && Route(&Forecast).Destination == SunIndex);
    Assert(Forecast.Ship.Velocity.Y < 0 && MeasureOrbit(Earth, Forecast.Ship).Eccentricity < 1.e-8);
    Assert(fabs(RemainingDeltaVMS(FuelRemaining(&Forecast)) -
                (RemainingDeltaVMS(FuelRemaining(&State) - 80) - 3000)) < 1.e-7);
    Assert(State.DepartureIndex == MoonIndex && State.FuelUsedKg == 0);
    State.DepartureIndex = EarthIndex;
    Assert(BuildItinerary(&State).Count == 1);
    Assert(fabs(Route(&State).TargetRadius() / AU - 1.5) < 1.e-12);
    Assert(!SolarBudget({86400, 1000, true}, 0));
    Assert(!SolarBudget({86400, 1000, false}, FuelCapacityKg));

    // A crossing generally has radial velocity. Circularization must remove it.
    const celestial_body &Sun = EpochSystem.Bodies[SunIndex];
    State.SimulationSeconds = 0;
    v2 Offset = {Route(&State).TargetRadius(), 0};
    State.Ship = {Sun.Position + Offset, Sun.Velocity + CircularVelocity(Offset, Sun.Mu) + v2{1, -2}};
    maneuver_node Capture = PlanCapture(&State);
    Assert(Capture.Original.Valid && Capture.ReferenceIndex == SunIndex && !Capture.Automatic());
    Assert(Capture.Original.Orbit.Eccentricity < 1.e-8 && Capture.Original.Direction.X < 0);
    Input.Maneuver = {};
    Input.Maneuver.TargetAction = CycleTarget;
    State.Ship = MakeInitialShip(Earth, true);
    Tick();
    Assert(!TransferSelected(&State) && !State.ArrivalSetting);
}

internal void
TestSatelliteSystems()
{
    for(int I = 0; I < SunIndex; ++I)
    {
        if(IsPlanet(I)) continue;
        int Parent = PlanetFor(I);
        const body_orbit &Orbit = Registry.Links[SolarIndex(I) - 1].Orbit;
        celestial_system Later = SystemAtTime(Orbit.PeriodSeconds);
        v2 R = EpochSystem.Bodies[I].Position - EpochSystem.Bodies[Parent].Position;
        v2 V = EpochSystem.Bodies[I].Velocity - EpochSystem.Bodies[Parent].Velocity;
        bool Triton = !strcmp(EpochSystem.Bodies[I].Name, "TRITON");
        Assert((R.X * V.Y - R.Y * V.X < 0) == Triton);
        if(Triton || !strcmp(EpochSystem.Bodies[I].Name, "NEREID"))
        {
            Assert(!strcmp(EpochSystem.Bodies[Parent].Name, "NEPTUNE"));
            Assert(Triton || Orbit.Eccentricity > 0.75);
            real64 Pe = -Orbit.MeanAnomalyAtEpoch * Orbit.PeriodSeconds / (2 * Pi64);
            for(int K = 0; K < 2; ++K)
            {
                celestial_system Sample = SystemAtTime(Pe + K * 0.5 * Orbit.PeriodSeconds);
                v2 P = Sample.Bodies[I].Position - Sample.Bodies[Parent].Position;
                real64 Expected = Orbit.SemiMajorKm * (1 + (K ? 1 : -1) * Orbit.Eccentricity);
                Assert(fabs(Length(P) - Expected) < 1.e-5);
            }
        }
        Assert(Length(Later.Bodies[I].Position - Later.Bodies[Parent].Position - R) < 1.e-5);
        camera_state View = {};
        FramePlanetSystem(Later, &View, I);
        Assert(View.BodyIndex == (uint32)Parent && View.Mode == CameraBody);
        camera_2d Map = MakeCamera(View.WorldCenter, GameViewWidth, GameViewHeight, View.ViewHeightKm);
        for(int J = 0; J < SunIndex; ++J)
            if(PlanetFor(J) == Parent) Assert(InCameraView(Map, Later.Bodies[J].Position));
        game_state State = {};
        State.DepartureIndex = (uint8)Parent;
        State.Target = TargetCode(I);
        Assert(Route(&State).Destination == I);
        flight_cursor Cursor({true, 0});
        const celestial_body &Moon = EpochSystem.Bodies[I];
        bool Martian = !strcmp(Moon.Name, "PHOBOS") || !strcmp(Moon.Name, "DEIMOS");
        bool Jovian = !strcmp(Moon.Name, "IO") || !strcmp(Moon.Name, "EUROPA") ||
                      !strcmp(Moon.Name, "GANYMEDE") || !strcmp(Moon.Name, "CALLISTO");
        if(Martian || Jovian)
        {
            Assert(!strcmp(EpochSystem.Bodies[Parent].Name, Martian ? "MARS" : "JUPITER"));
            Assert(Route(&State).BeyondSatelliteHill() == Martian);
        }
        spacecraft Probe = {Moon.Position + v2{Moon.RadiusKm + 1, 0}, Moon.Velocity - v2{2, 0}};
        bool Flying = Cursor.Advance(Earth, &Probe, 1);
        Assert(!Flying && fabs(Length(Probe.Position - Cursor.System.Bodies[I].Position) - Moon.RadiusKm) < 1.e-5);
        State = {};
        State.Ship = MakeInitialShip(Earth);
        State.DisplayFrame = (uint8)(I + 1);
        State.Camera = {Moon.Position, 36000, CameraBody, (uint32)I};
        game_input Input = {};
        game_memory Memory = {};
        Memory.IsInitialized = true;
        Memory.PermanentStorage = &State;
        Input.Maneuver.ToggleFrame = ShowLocalSystem;
        GameUpdate(&Memory, &Input, 1.0f / 120);
        Assert(FrameIndex(&State) == I && State.Camera.BodyIndex == (uint32)Parent);
        Input.Maneuver.ToggleFrame = 0;
        GameUpdate(&Memory, &Input, 1.0f / 120);
        Assert(Length(State.Camera.WorldCenter - SystemAtTime(State.SimulationSeconds).Bodies[Parent].Position) == 0);
    }
}

internal void
TestLocalHohmann()
{
    celestial_system System = SystemAtTime(123456);
    for(const celestial_body &Center : System.Bodies)
    {
        real64 Hill = SatelliteHillKm(Center.Index);
        if(Hill > 0 && Hill <= Center.RadiusKm + 200)
        {
            Assert(LocalBody(System, Center.Position + v2{Center.RadiusKm + 500, 0}) == PlanetFor(Center.Index));
            continue;
        }
        bool Small = Hill > 0 && Hill < 2 * (Center.RadiusKm + 800);
        uint16 Goal = Small ? 200 : 800;
        game_state State = {};
        State.SimulationSeconds = 123456;
        State.DisplayFrame = 1 + EarthIndex; // Viewing Earth must not change the local orbit.
        v2 R = {Center.RadiusKm + (Small ? 150 : 500), 0};
        State.Ship = {Center.Position + R, Center.Velocity + CircularVelocity(R, Center.Mu)};
        game_input Input = {};
        game_memory Memory = {};
        Input.Maneuver.Toggle = 1;
        UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
        Assert(!State.Node.Visible());
        Input.Maneuver.Toggle = ToggleHohmann;
        State.ArrivalSetting = Goal;
        UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
        Assert(State.Node.IsHohmann() && State.Node.ReferenceIndex == Center.Index);
        hohmann_transfer Expected = PlanHohmann(R.X, Center.RadiusKm + Goal, Center.Mu,
                                               DryMassKg, FuelCapacityKg, ExhaustVelocityMS, MaxThrustN);
        Assert(fabs(State.Node.DeltaVMS - Expected.DepartureMS) < 0.1);
        Input = {};
        Input.Maneuver.AltitudeStepKm = -1000;
        UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
        Assert(State.Node.TargetAltitudeKm == 100 && State.Node.DeltaVMS < 0 && !State.Node.Automatic());
        ArmManeuver(Earth, &State);
        Assert(State.Node.Automatic() && State.Node.ReferenceIndex == Center.Index);
        if(Center.Index == MoonIndex)
        {
            Input = {};
            for(int Tick = 0; Tick < 10000 && (State.Node.Automatic() || State.Node.Cruising); ++Tick)
                UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
            Assert(State.Node.Pilot == pilot_mode::Complete && State.Node.ArrivalSeconds > 0);
            Input.Maneuver.Toggle = ToggleHohmann;
            UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
            Assert(State.Node.DeltaVMode == delta_v_mode::Arrival && State.Node.ReferenceIndex == MoonIndex);
            Assert(State.Node.DeltaVMS < 0 && !State.Node.Automatic());
            ArmManeuver(Earth, &State);
            Input = {};
            for(int Tick = 0; Tick < 10000 && State.Node.Automatic(); ++Tick)
                UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
            Assert(State.Node.Pilot == pilot_mode::Complete);
            celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
            orbit_info Orbit = MeasureOrbit(Moon, State.Ship);
            Assert(Orbit.Eccentricity < 0.002 && fabs(Orbit.PeriapsisKm - Moon.RadiusKm - 100) < 5);
        }
    }
}

internal void
TestPlanSelection()
{
    game_state State = {};
    State.Ship = MakeInitialShip(Earth, true);
    game_memory Memory = {};
    auto Press = [&](uint8 Action, int16 Step = 0)
    {
        game_input Input = {};
        Input.Maneuver.TargetAction = Action;
        Input.Maneuver.AltitudeStepKm = Step;
        UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    };
    Press(CycleTarget);
    Assert(State.Target == TargetCode(MoonIndex) && !ConfirmedItinerary(&State).Count);
    Press(0, 100);
    Press(AddToPlan);
    Press(AddToPlan);
    Assert(State.LegCount == 1 && State.Legs[0].Setting == 600);
    Assert(DraftingStop(&State) && State.DepartureIndex == MoonIndex && !State.Target);
    Press(CycleTarget);
    Press(CycleTarget);
    transfer_route Preview = RequestedTrip(&State);
    Assert(Preview.Origin == MoonIndex && Preview.Destination == FlightIndex(BodyIndexByName(SystemConfig, BodyCount, "MARS")));
    Assert(Route(&State).Destination == EarthIndex && State.LegCount == 1);
    State.Target = 0;
    Press(CycleTarget);
    Press(0, 100);
    Assert(State.Target == TargetCode(EarthIndex) && State.LegCount == 1);
    Assert(ConfirmedItinerary(&State).Legs[0].Trip.AltitudeKm == 600);
    Press(AddToPlan);
    Assert(State.LegCount == 2 && State.Legs[1].Origin == MoonIndex && State.Legs[1].Setting == 700);
    Press(CycleTarget);
    Assert(State.LegCount == 2 && !State.Node.Visible());
    for(int I = 0; I < BodyCount && State.Target; ++I) Press(CycleTarget);
    Assert(!State.Target && ConfirmedItinerary(&State).Count == 2);
    SelectLeg(&State, State.Legs[0]);
    Assert(State.Target == TargetCode(MoonIndex) && State.ArrivalSetting == 600);
    AdvancePlan(&State);
    Assert(State.LegCount == 1 && State.Target == TargetCode(EarthIndex) && !State.Node.Automatic());
    Press(ClearPlan);
    Assert(!State.LegCount && !TransferSelected(&State));
    Press(CycleTarget);
    Press(AddToPlan);
    SelectLeg(&State, State.Legs[0]);
    State.Node = {90, 50};
    State.Node.DeltaVMode = delta_v_mode::Transfer;
    DisplayPlan = ConfirmedItinerary(&State);
    Press(ClearPlan);
    Assert(!State.LegCount && !DisplayPlan.Count && !State.Target && !State.Node.Visible());
    Press(CycleTarget);
    Press(AddToPlan);
    SelectLeg(&State, State.Legs[0]);
    State.Node = {0, 5};
    State.Node.Held = State.Node.Cruising = State.Node.CheckedMidcourse = true;
    State.Node.DeltaVMode = delta_v_mode::Transfer;
    State.Node.Pilot = pilot_mode::Complete;
    State.Node.ArrivalSeconds = 2000;
    Press(ClearPlan);
    Assert(!State.LegCount && State.Node.Cruising && State.Target == TargetCode(MoonIndex));
}

internal void
TestTransferControls()
{
    game_state State = {};
    game_memory Memory = {};
    game_input Input = {};
    State.Ship = MakeInitialShip(Earth, true);
    Input.Maneuver.AltitudeStepKm = -100;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    Assert(HohmannAltitude(&State) == 3600);
    {
        game_state Ellipse = {};
        Ellipse.Ship = MakeInitialShip(Earth);
        orbit_info Orbit = MeasureOrbit(Earth, Ellipse.Ship);
        game_input Open = {};
        Open.Maneuver.Toggle = ToggleHohmann;
        UpdateFlight(Earth, &Ellipse, &Open, 1.0 / 120, &Memory);
        // Starting at Pe, skip the crossing that is too late to prepare for.
        Assert(Ellipse.Node.Seconds > Orbit.PeriodSeconds * 0.95 &&
               Ellipse.Node.Seconds < Orbit.PeriodSeconds * 1.05 && Ellipse.Node.DeltaVMS > 0);
        game_input Lower = {};
        Lower.Maneuver.AltitudeStepKm = -4000;
        UpdateFlight(Earth, &Ellipse, &Lower, 1.0 / 120, &Memory);
        Assert(Ellipse.Node.Seconds > Orbit.PeriodSeconds * 0.45 &&
               Ellipse.Node.Seconds < Orbit.PeriodSeconds * 0.55 && Ellipse.Node.DeltaVMS < 0);
        Assert(!Ellipse.Node.Automatic() && Ellipse.FuelUsedKg == 0);
        ArmManeuver(Earth, &Ellipse);
        Assert(Ellipse.Node.Automatic());
    }
    State.ArrivalSetting = 300;
    Input = {};
    Input.Maneuver.Toggle = ToggleHohmann;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    Assert(State.Node.DeltaVMS < 0 && State.Node.TargetAltitudeKm == 300);
    State.Node = {};
    State.ArrivalSetting = 0;
    Input = {};
    State.Target = TargetCode(MoonIndex);
    State.Node = {120, 0.01};
    State.Node.DeltaVMode = delta_v_mode::Correction;
    State.Node.ArrivalSeconds = 10000;
    maneuver_input Skip = {};
    Skip.Toggle = true;
    EditManeuver(Earth, &State.Node, &State, Skip);
    Assert(State.Node.Cruising && State.Node.CheckedMidcourse && State.Node.ArrivalSeconds == 10120);
    State.Node = {};
    Assert(!DepartureIssue(&State, Route(&State)));
    State.Ship.Velocity = State.Ship.Velocity * 1.1;
    Assert(DepartureIssue(&State, Route(&State)));
    State.Ship = MakeInitialShip(Earth, true);
    State.Node = {300, 3000};
    State.Node.DeltaVMode = delta_v_mode::Transfer;
    Input.Maneuver.AltitudeStepKm = 100;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    Assert(!State.Node.Visible() && Route(&State).AltitudeKm == 600);
    Input.Maneuver.AltitudeStepKm = -1000;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    Assert(Route(&State).AltitudeKm == 100);
    celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship = {Moon.Position + v2{2200, 0}, Moon.Velocity + v2{0, sqrt(Moon.Mu / 2200)}};
    Input = {};
    Input.Maneuver.TargetAction = CycleTarget;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    transfer_route Trip = Route(&State);
    Assert(Trip.Origin == MoonIndex && Trip.Destination == EarthIndex && !DepartureIssue(&State, Trip));
    flight_prediction Path = {};
    Path.Count = 1;
    Path.Times[0] = 1200;
    Path.TargetTime = 600;
    Path.TargetRange = Trip.TargetRadius();
    Path.TargetSpeed = 11;
    real64 Brake = CaptureEstimateMS(Path, Trip.Destination);
    Assert(fabs(Brake - 1000 * (11 - sqrt(Earth.Mu / Trip.TargetRadius()))) < 1.e-8);
    Assert(ArrivalFeasible(Path, Trip, FuelCapacityKg) && !ArrivalFeasible(Path, Trip, 0));
    Path.Impact = true;
    Assert(CaptureEstimateMS(Path, Trip.Destination) < 0);
    Assert(!ArrivalFeasible(Path, Trip, FuelCapacityKg));
    Path.Impact = false;
    Path.TargetTime = Path.Duration();
    Assert(CaptureEstimateMS(Path, Trip.Destination) < 0);
#if HANDMADE_INTERNAL
    maneuver_node Preview = {120, -2};
    Preview.DeltaVMode = delta_v_mode::Correction;
    Preview.Original.Valid = Preview.Original.Feasible = true;
    Assert(DebugShowBudget(Preview, GameViewHeight));
    Preview.Pilot = pilot_mode::Cancelled;
    Assert(!DebugShowBudget(Preview, GameViewHeight));
    Preview.Pilot = pilot_mode::Burning;
    Preview.FiredSeconds = 0.01;
    Assert(!DebugShowBudget(Preview, GameViewHeight));
#endif
}

internal void
TestLunarFlightControls()
{
    game_state State = {};
    game_memory Memory = {};
    game_input Input = {};
    constexpr real64 Dt = 1.0 / 120;
    State.Ship = MakeInitialShip(Earth);
    Input.Maneuver.TargetAction = CycleTarget;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.Target == TargetCode(MoonIndex) && !State.Node.Visible());
    State.Node.Held = true;
    State.Node.DeltaVMode = delta_v_mode::Transfer;
    State.Node.Pilot = pilot_mode::Complete;
    State.Node.Cruising = true;
    State.Node.ArrivalSeconds = 1000;
    Input = {};
    Input.Maneuver.Execute = true;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(!State.Node.Cruising && State.SimulationSeconds == 2 * Dt);

    celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship = {Moon.Position + v2{2300, 0}, Moon.Velocity + v2{-0.3, 2.3}};
    maneuver_input Capture = {};
    Capture.Toggle = true;
    EditManeuver(Earth, &State.Node, &State, Capture);
    Assert(State.Node.DeltaVMode == delta_v_mode::Capture && State.Node.DeltaVMS < 0);
    Assert(State.Node.Original.Orbit.Bound && State.Node.Original.Orbit.Eccentricity < 1.e-8);
    Assert(!State.Node.Automatic() && !State.Node.Held);
    ArmManeuver(Earth, &State);
    Assert(State.Node.Automatic());
    State.Node = {};

    // Both endpoints lie outside the lunar disk. A segment crossing still ends flight.
    State.Ship = {Moon.Position - v2{2000, 0}, Moon.Velocity + v2{2500, 0}};
    flight_prediction Contact;
    PredictFlight(Earth, &Contact, State.Ship, 0, FlightEpoch(&State));
    Assert(Contact.Impact && Contact.Count > 0);
    real64 BeforeContact = State.SimulationSeconds;
    Input = {};
    Input.WarpKeys = 4;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(fabs(State.SimulationSeconds - BeforeContact - Contact.Duration()) < 1.e-5);
    Assert(Length(State.Ship.Position - Contact.Points[Contact.Count - 1]) < 0.001);
    Assert(State.Crashed && !State.Node.Visible());
    real64 Frozen = State.SimulationSeconds;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.SimulationSeconds == Frozen);
    Input = {};
    Input.Controllers[0].IsConnected = true;
    Input.Controllers[0].MoveDown = {1, true};
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(!State.Crashed && State.SimulationSeconds == 0);
}

internal void
TestTransferPrediction()
{
    if constexpr(FlightIntegrator != integrator::VelocityVerlet) return;
    // A single ideal departure burn reaches lunar distance, not necessarily the Moon.
    spacecraft Ship = {Earth.Position + v2{7000, 0}, CircularVelocity({7000, 0}, Earth.Mu)};
    flight_prediction Path;
    PredictFlight(Earth, &Path, Ship, 600, {true, 0});
    Assert(Path.ReachedNode && Path.Duration() < 6000);
    maneuver_preview Burn = PreviewManeuver(Earth, Path, 3040, FuelCapacityKg);
    Assert(Burn.Valid);
    PredictFlight(Earth, &Path, Burn.After, 5 * 86400.0, {true, 600});
    Assert(Path.ReachedNode && !Path.Impact && Path.Duration() == MaxPredictionSeconds);
    Assert(Length(Path.AtNode.Position - Earth.Position) > LunarOrbit.SemiMajorKm);
    Assert(Path.Count < flight_prediction::Capacity);
}

internal void
TestLunarPrediction()
{
    // Check an off-epoch lunar pass against real 200x updates, with the node
    // between prediction samples. Omitting or freezing the Moon breaks this test.
    game_state State = {};
    State.SimulationSeconds = 0.25 * LunarOrbit.PeriodSeconds;
    celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship = {Moon.Position + v2{2500, 0}, Moon.Velocity + v2{0, 1.4}};
    constexpr real64 Dt = 1.0 / 120;
    constexpr int Ticks = 1080;
    constexpr real64 Seconds = Ticks * 200 * Dt;
    flight_prediction Path;
    PredictFlight(Earth, &Path, State.Ship, Seconds, FlightEpoch(&State));
    Assert(Path.ReachedNode && Path.Times[0] < 20);
    spacecraft Predicted = Path.AtNode;
    v2 End = Path.Points[Path.Count - 1];
    PredictFlight(Earth, &Path, State.Ship, 0, FlightEpoch(&State));
    Assert(Length(Path.Points[Path.Count - 1] - End) == 0);
    PredictFlight(Earth, &Path, State.Ship, Seconds);
    Assert(Path.ReachedNode && Length(Path.AtNode.Position - Predicted.Position) > 500);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        game_input Input = {};
        game_memory Memory = {};
        Input.Controllers[0].IsConnected = true;
        Input.Controllers[0].MoveUp.EndedDown = true;
        for(int I = 0; I < Ticks; ++I) UpdateFlight(Earth, &State, &Input, Dt, &Memory);
        Assert(Length(State.Ship.Position - Predicted.Position) < 0.1);
        Assert(Length(State.Ship.Velocity - Predicted.Velocity) < 0.0001);
    }
}

internal void
TestConservation()
{
    v2 R = {7000, 0};
    v2 V = CircularVelocity(R, Earth.Mu);
    orbital_invariants Circle = MeasureInvariants(R, V, Earth.Mu);
    Assert(fabs(Circle.Energy + Earth.Mu / 14000.0) < 1.e-10);
    Assert(fabs(2 * Circle.Kinetic + Circle.Potential) < 1.e-10);
    Assert(MeasureInvariants(R, V * -1, Earth.Mu).H == -Circle.H);
    Assert(fabs(MeasureInvariants(R, V * sqrt(2.0), Earth.Mu).Energy) < 1.e-10);
#if HANDMADE_INTERNAL
    debug_conservation Stats = {};
    spacecraft Ship = {Earth.Position + R, V, 0, 0};
    DebugBeginCoast(&Stats, Ship, Earth);
    Ship.Velocity = V * 1.1;
    DebugTrackCoast(&Stats, Ship, Earth, true);
    Assert(Stats.PeakEnergy == 0 && Stats.PeakH == 0);
    real64 Reference = Stats.Current.Energy;
    for(int I = 0; I < 4000; ++I)
    {
        DebugBeginCoast(&Stats, Ship, Earth);
        IntegrateFlight(Earth, &Ship, 200.0 / 120.0, integrator::VelocityVerlet);
        DebugTrackCoast(&Stats, Ship, Earth, false);
    }
    Assert(Stats.Reference.Energy == Reference);
    Assert(Stats.PeakEnergy > 0 && Stats.PeakEnergy < 1.e-4 && Stats.PeakH < 1.e-6);
#endif
}

internal void
TestOrbitIntegrators()
{
    // Exactly one analytical period, independent of the live launch settings.
    constexpr real64 Radius = 7000.0;
    real64 Speed = sqrt(Earth.Mu / Radius);
    real64 Period = 2.0 * Pi64 * Radius / Speed;
    constexpr int Steps = 7000;
    auto MaxRadiusError = [&](integrator Method)
    {
        spacecraft Ship = {Earth.Position + v2{Radius, 0}, {0, Speed}, 0, 0};
        real64 Maximum = 0.0;
        for(int I = 0; I < Steps; ++I)
        {
            IntegrateFlight(Earth, &Ship, Period / Steps, Method);
            real64 Error = fabs(Length(Ship.Position - Earth.Position) - Radius);
            Assert(isfinite(Error));
            Maximum = fmax(Maximum, Error);
        }
        return Maximum;
    };
    real64 ExplicitError = MaxRadiusError(integrator::ExplicitEuler);
    real64 SemiImplicitError = MaxRadiusError(integrator::SemiImplicitEuler);
    real64 VerletError = MaxRadiusError(integrator::VelocityVerlet);
    Assert(VerletError < 0.01 && VerletError < SemiImplicitError);
    Assert(SemiImplicitError < ExplicitError);
}

internal void
TestCamera()
{
    constexpr real64 Tolerance = 1.0e-9;
    camera_2d Camera = MakeCamera({100.0, -50.0}, 1280, 720, 18000.0);
    v2 Ship = Camera.WorldCenter + v2{7000.0, 500.0};
    v2 Pixel = WorldToScreen(Camera, Ship);
    Assert(Length(Pixel - v2{920.0, 340.0}) < Tolerance);
    Assert(Length(ScreenToWorld(Camera, Pixel) - Ship) < Tolerance);

    camera_2d Zoomed = MakeCamera(Camera.WorldCenter, 1280, 720, 9000.0);
    Assert(Length(WorldToScreen(Zoomed, Ship) - v2{1200.0, 320.0}) < Tolerance);
    real64 Radius = PlanetRadiusInPixels(Camera, Earth.RadiusKm, 1.0);
    Assert(fabs(PlanetRadiusInPixels(Zoomed, Earth.RadiusKm, 0.5) - Radius) < Tolerance);
}

internal void
TestCameraControls()
{
    camera_state View = {};
    ResetCamera(Earth, &View);
    game_input Input = {};
    game_controller_input *Keys = GetController(&Input, 0);
    Keys->IsConnected = true;
    Keys->Back.HalfTransitionCount = 2;
    Input.WheelSteps = 4;
    UpdateCamera(EpochSystem, &View, &Input, {7000, 0}, 1.0 / 60.0);
    Assert(View.Mode == CameraShip && View.ViewHeightKm == 18000.0);

    Keys->Back.HalfTransitionCount = 0;
    Input.WheelSteps = 0;
    UpdateCamera(EpochSystem, &View, &Input, {7000, 10}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7000 && View.WorldCenter.Y == 10);

    Keys->ActionRight.EndedDown = true;
    UpdateCamera(EpochSystem, &View, &Input, {7000, 10}, 1.0 / 60.0);
    Assert(View.Mode == CameraFree && View.WorldCenter.X == 7150);
    Keys->ActionRight.EndedDown = false;
    UpdateCamera(EpochSystem, &View, &Input, {8000, 20}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7150 && View.WorldCenter.Y == 10);

    game_controller_input *Pad = GetController(&Input, 1);
    Pad->IsConnected = true;
    Pad->ActionDown.EndedDown = true;
    Pad->StickAverageX = 0.5f;
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 7225 && View.WorldCenter.Y == 10);

    Pad->StickAverageX = 0.0f;
    Input.MouseDrag = {0.25, -0.5};
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 60.0);
    Assert(View.WorldCenter.X == 2725 && View.WorldCenter.Y == -8990);
}

internal void
TestCameraTargetCycle()
{
    camera_state View = {};
    game_input Input = {};
    auto &Keys = Input.Controllers[0];
    Keys.IsConnected = true;
    v2 Ship = Earth.Position + v2{7000, 0};
    // Isolate the two-body edge and off-screen selection cases from other entries.
    celestial_system Pair = EpochSystem;
    for(int I = 2; I < BodyCount; ++I) Pair.Bodies[I].Position = {10 * MaxViewHeightKm, 0};
    auto Tick = [&]() { UpdateCamera(Pair, &View, &Input, Ship, 1.0 / 120); };
    auto Space = [&]()
    {
        Keys.Back = {2, false}; // Pressed and released between updates.
        Tick();
        Keys.Back = {};
    };

    ResetCamera(Earth, &View);
    Space();
    Assert(View.Mode == CameraShip && Length(View.WorldCenter - Ship) == 0);
    Space();
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - Earth.Position) == 0);

    FramePlanetSystem(EpochSystem, &View, EarthIndex);
    View.Mode = CameraFree;
    real64 Height = View.ViewHeightKm;
    Space();
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - Earth.Position) == 0);
    Keys.Back = {1, true};
    Tick();
    Keys.Back = {0, true};
    Tick(); // Holding Space must not advance again.
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - MoonAtEpoch.Position) == 0);
    Assert(View.ViewHeightKm == Height);
    Space();
    Assert(View.Mode == CameraShip && Length(View.WorldCenter - Ship) == 0);
    Space();
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - Earth.Position) == 0);

    // A sliver of the Moon is insufficient. Move its center one km inside the right edge.
    constexpr real64 HalfWidth = 18000.0 * GameViewWidth / GameViewHeight;
    View = {MoonAtEpoch.Position - v2{HalfWidth + 1, 0}, 36000, CameraFree, 0};
    Space();
    Assert(View.Mode == CameraShip && Length(View.WorldCenter - Ship) == 0);
    View = {MoonAtEpoch.Position - v2{HalfWidth - 1, 0}, 36000, CameraFree, 0};
    Space();
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - MoonAtEpoch.Position) == 0);
    Space(); // The ship can be off screen. The Moon is now outside the new view.
    Assert(View.Mode == CameraShip && Length(View.WorldCenter - Ship) == 0);
    Space();
    Assert(View.Mode == CameraBody && Length(View.WorldCenter - Earth.Position) == 0);

    // No visible centers, even after switching to the ship.
    Ship = {100000, 200000};
    View = {{-100000, 0}, 36000, CameraFree, 0};
    Space();
    Space();
    Assert(View.Mode == CameraShip && Length(View.WorldCenter - Ship) == 0);
}

internal void
TestDrawing()
{
#if HANDMADE_INTERNAL
    char ScaleLabel[24];
    DebugScaleLabel(ScaleLabel, LD - 1);
    Assert(strcmp(ScaleLabel, "384399 KM") == 0);
    DebugScaleLabel(ScaleLabel, LD);
    Assert(strcmp(ScaleLabel, "1.00 LD") == 0);
    DebugScaleLabel(ScaleLabel, AU - 1);
    Assert(strstr(ScaleLabel, " LD") != nullptr);
    DebugScaleLabel(ScaleLabel, AU);
    Assert(strcmp(ScaleLabel, "1.00 AU") == 0);
    DebugScaleLabel(ScaleLabel, 5.0 * 500000000);
    Assert(strcmp(ScaleLabel, "16.71 AU") == 0);
#endif
    // Five visible columns plus one padding pixel per row.
    uint32 Pixels[5][6] = {};
    game_offscreen_buffer Buffer = {Pixels, 5, 5, (int)sizeof(Pixels[0])};
    ClearBuffer(&Buffer, 1);
    DrawLine(&Buffer, {2, 8}, {2, -3}, 2);
    Assert(Pixels[0][2] == 2 && Pixels[4][2] == 2);
    DrawCircle(&Buffer, {2, 2}, 2, 3);
    Assert(Pixels[2][2] == 2 && Pixels[2][4] == 3);
    DrawFilledCircle(&Buffer, {0, 0}, 2, 4);
    Assert(Pixels[0][0] == 4 && Pixels[2][2] == 2);
    DrawFilledTriangle(&Buffer, {2, 0}, {-2, 4}, {6, 4}, 5);
    Assert(Pixels[2][2] == 5 && Pixels[0][4] == 1);
    DrawTriangle(&Buffer, {2, 0}, {6, 4}, {-2, 4}, 6);
    Assert(Pixels[2][2] == 5 && Pixels[4][4] == 6);
    for(int Y = 0; Y < 5; ++Y) Assert(Pixels[Y][5] == 0);
#if HANDMADE_INTERNAL
    // The dial uses world directions. Screen Y is inverted only for drawing.
    Assert(DebugDirectionDegrees({0, 1}) == 0);
    Assert(fabs(DebugDirectionDegrees({-1, 0}) - 90) < 1.e-9);
    Assert(fabs(DebugDirectionDegrees({1, 0}) + 90) < 1.e-9);
    Assert(fabs(DebugDirectionDegrees(ShipForward(Pi64 / 4)) - 45) < 1.e-9);
#endif
}
#endif

extern "C" __declspec(dllexport)
GAME_GET_SOUND_SAMPLES(GameGetSoundSamples)
{
    game_state *State = (game_state *)Memory->PermanentStorage;
    const int16 ToneVolume = 2000;
    const real32 PhaseStep = 2.0f * Pi32 * (real32)State->ToneHz /
                             (real32)SoundBuffer->SamplesPerSecond;
    real32 tSine = State->AudioPhase;

    int16 *SampleOut = SoundBuffer->Samples;
    for(int SampleIndex = 0;
        SampleIndex < SoundBuffer->SampleCount;
        ++SampleIndex)
    {
        real32 SineValue = sinf(tSine);
        int16 SampleValue = (int16)(SineValue * ToneVolume);

        *SampleOut++ = SampleValue;
        *SampleOut++ = SampleValue;

        tSine += PhaseStep;
        if(tSine >= 2.0f * Pi32) tSine -= 2.0f * Pi32;
    }
    State->AudioPhase = tSine;

}

internal void
DrawOrbitMarker(game_offscreen_buffer *Buffer, camera_2d Camera, v2 BodyCenter,
                orbit_marker Marker, const char *Name, uint32 Color, int PanelBottom)
{
    if(!Marker.Visible) return;
    v2 P = WorldToScreen(Camera, Marker.Position);
    if(P.X < 0 || P.Y < 0 || P.X >= Buffer->Width || P.Y >= Buffer->Height) return;
    // Individual apsides may be too close to the primary to label at system scale.
    if(Length(P - BodyCenter) < CompactOrbitPixels) return;

    char Label[48];
    int Width = 12 * sprintf_s(Label, "%s %.0f KM", Name, Marker.AltitudeKm);
    // Keep labels on the same side through small numerical changes at the axes.
    int X = (int)round(P.X) + (P.X >= BodyCenter.X - 1 ? 17 : -Width - 17);
    int Y = (int)round(P.Y) + (P.Y <= BodyCenter.Y + 1 ? -30 : 16);
    if(Y < 4) Y = (int)P.Y + 16;
    if(Y + 18 > Buffer->Height) Y = (int)P.Y - 30;
    int MinX = 5, MaxX = Buffer->Width - 5;
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowHUD)
    {
        if(Y - 4 < DebugFlightPanelsBottom) MinX += DebugPanelInset;
        if(Y - 4 < PanelBottom && Buffer->Width - DebugPanelInset >= 350)
            MaxX -= DebugPanelInset;
    }
#endif
    if(X < MinX) X = (int)P.X + 17;
    if(X + Width > MaxX) X = (int)P.X - Width - 17;

    DrawCircle(Buffer, P, OrbitMarkerRadius, Color);
    for(int Row = Y - 4; Row < Y + 18; ++Row)
        DrawSpan(Buffer, Row, X - 5, X + Width + 5, 0x091522);
    DrawBitmapText(Buffer, X, Y, Label, 2, Color);
}

#if HANDMADE_INTERNAL
struct transfer_encounter
{
    real64 Seconds, Height;
    v2 Position;
    real64 CaptureMS = -1;
};

internal transfer_encounter
Encounter(const flight_prediction &Path, real64 Offset, int Destination)
{
    if(Path.TargetTime <= 0 || Path.TargetTime >= Path.Duration() || Path.TargetRange > 100000) return {};
    return {Offset + Path.TargetTime, Path.TargetRange - EpochSystem.Bodies[Destination].RadiusKm, Path.TargetPosition};
}

// Evaluate only the ancestors needed to project a cached geocentric path.
internal v2
MapBodyPosition(int Solar, real64 Seconds)
{
    if(!Solar) return {};
    const orbit_link &Link = Registry.Links[Solar - 1];
    celestial_body Parent = {}, Body = {};
    Parent.Position = MapBodyPosition(Link.Parent, Seconds);
    EvaluateBodyOrbit(&Body, Parent, Link.Orbit, Seconds);
    return Body.Position;
}

#if HANDMADE_SLOW
internal void
TestMapPrediction()
{
    // Test short spans, a boundary crossing and the analytic long-step fallback.
    map_ephemeris Map;
    real64 Time = 123456;
    celestial_system Current = SystemAtTime(Time);
    real64 Steps[] = {1, 19, 10, 29, 4, 16, 450, 5};
    for(real64 Dt : Steps)
    {
        Time += Dt;
        celestial_system Sample;
        Map.Sample(Sample, Current, Time, Dt);
        celestial_system Exact = SystemAtTime(Time);
        v2 Origin = MapBodyPosition(SolarIndex(EarthIndex), Time);
        for(int I = 0; I < BodyCount; ++I)
        {
            v2 Projected = MapBodyPosition(SolarIndex(I), Time) - Origin;
            Assert(Length(Projected - Exact.Bodies[I].Position) < 1.e-5);
            Assert(Length(Sample.Bodies[I].Position - Exact.Bodies[I].Position) < 0.001);
            Assert(Length(Sample.Bodies[I].Velocity - Exact.Bodies[I].Velocity) < 1.e-5);
        }
        Current = Sample;
    }
    spacecraft Ship = MakeInitialShip(Earth, true);
    flight_prediction Precise, Display;
    PredictFlight(Earth, &Precise, Ship, 120, {true, Time});
    PredictFlight(Earth, &Display, Ship, 120, {true, Time}, nullptr, false, MoonIndex, false, false, 0, true);
    Assert(Display.ReachedNode && Precise.ReachedNode && Display.Count == Precise.Count);
    Assert(Length(Display.AtNode.Position - Precise.AtNode.Position) < 0.001);
    for(int I = 0; I < Display.Count; ++I)
        Assert(Length(Display.Points[I] - Precise.Points[I]) < 0.001);
}
#endif

internal real64
DrawManeuverPath(const celestial_body &Body, game_offscreen_buffer *Buffer,
                 camera_2d Camera, maneuver_preview *Plan, flight_epoch Epoch,
                 transfer_encounter *Approach, real64 Offset, const celestial_body *Anchor, bool Transfer, int Destination,
                 real64 SolarRadius, real64 PlanetDuration, bool Held)
{
    // A confirmed or proposed transfer has a fixed cutoff state and absolute epoch.
    // Cache map coordinates, never pixels, so zoom and pan remain responsive.
    struct transfer_cache
    {
        flight_prediction Path;
        spacecraft After;
        real64 EpochSeconds;
        int Frame;
        bool Valid;
        int Destination;
        real64 SolarRadius;
        real64 CaptureMS;
        bool Transfer;
        real64 PlanetDuration;
        v2 Origin, Relative[flight_prediction::Capacity];
    };
    local_persist transfer_cache Cache = {};
    bool Fixed = Held || Transfer;
    int Frame = Anchor ? Anchor->Index : EarthIndex;
    flight_prediction &Future = Cache.Path;
    bool Hit = Fixed && Cache.Valid && Cache.Transfer == Transfer && Cache.PlanetDuration == PlanetDuration &&
               Cache.SolarRadius == SolarRadius && Cache.Destination == Destination && (Transfer || Cache.Frame == Frame) &&
               fabs(Cache.EpochSeconds - Epoch.Seconds) < 1.e-5 &&
               Cache.After.Position.X == Plan->After.Position.X && Cache.After.Position.Y == Plan->After.Position.Y &&
               Cache.After.Velocity.X == Plan->After.Velocity.X && Cache.After.Velocity.Y == Plan->After.Velocity.Y;
    if(!Hit)
    {
        if(PlanetDuration > 0)
        {
            PlanetPass(Plan->After, Epoch, Destination, PlanetDuration, &Future, EarthIndex);
            Cache.CaptureMS = CaptureEstimateMS(Future, Destination);
        }
        else if(SolarRadius > 0)
        {
            solar_pass Pass = SolarPass(Plan->After, Epoch, SolarRadius, &Future, EarthIndex);
            Cache.CaptureMS = Pass.Reached ? Pass.CircularizeMS : -1;
        }
        else
        {
            PredictFlight(Body, &Future, Plan->After, 0, Epoch, Transfer ? nullptr : Anchor,
                          false, Destination, Transfer, false, 0, !Transfer);
            if(Transfer) Cache.CaptureMS = CaptureEstimateMS(Future, Destination);
        }
        Cache.Valid = Fixed;
        if(Fixed)
        {
            Cache.Transfer = Transfer;
            Cache.PlanetDuration = PlanetDuration;
            Cache.After = Plan->After;
            Cache.EpochSeconds = Epoch.Seconds;
            Cache.Frame = Transfer ? -1 : Frame;
            Cache.SolarRadius = SolarRadius;
            Cache.Origin = Anchor ? Anchor->Position : v2{};
            Cache.Destination = Destination;
        }
    }
    // All transfers are stored in Earth coordinates, independently of the camera.
    if(Transfer && Cache.Frame != Frame)
    {
        for(int I = 0; Anchor && I < Future.Count; ++I)
        {
            real64 Time = Cache.EpochSeconds + Future.Times[I];
            v2 Position = MapBodyPosition(SolarIndex(Frame), Time) - MapBodyPosition(SolarIndex(EarthIndex), Time);
            Cache.Relative[I] = Future.Points[I] - Position;
        }
        Cache.Frame = Frame;
    }
    const v2 *Points = Transfer && Anchor ? Cache.Relative : Future.Points;
    v2 Shift = Fixed && Anchor ? Anchor->Position - (Transfer ? v2{} : Cache.Origin) : v2{};
    if(SolarRadius > 0 && Future.TargetTime > 0)
        *Approach = {Offset + Future.TargetTime, SolarRadius - EpochSystem.Bodies[SunIndex].RadiusKm, Future.TargetPosition};
    else *Approach = Encounter(Future, Offset, Destination);
    if(Transfer) Approach->CaptureMS = Cache.CaptureMS;
    v2 Start = Plan->After.Position;
    if(Anchor) Start = Anchor->Position + (Start - SystemAtTime(Epoch.Seconds).Bodies[Anchor->Index].Position);
    v2 Previous = WorldToScreen(Camera, Start);
    for(int I = 0; I < Future.Count; ++I)
    {
        if((SolarRadius > 0 || PlanetDuration > 0) && Future.Times[I] + Offset < 0)
        {
            Previous = WorldToScreen(Camera, Points[I] + Shift);
            continue;
        }
        v2 Point = WorldToScreen(Camera, Points[I] + Shift);
        DrawLine(Buffer, Previous, Point, DebugNodeColor);
        Previous = Point;
    }
    Plan->Impact |= Future.Impact;
    if(Future.Impact) DrawFilledCircle(Buffer, Previous, 6, 0xFF664B);
    return Future.Duration();
}
#endif

internal void
DrawBodyOrbit(game_offscreen_buffer *Buffer, camera_2d Camera, v2 Focus, const body_orbit &Orbit)
{
    // Cull distant orbits before tessellating their ellipses.
    real64 Distance = Length(Camera.WorldCenter - Focus);
    real64 HalfDiagonal = Length(Camera.ScreenCenter) / Camera.PixelsPerKm;
    real64 A = Orbit.SemiMajorKm;
    if(Distance + HalfDiagonal < A * (1 - Orbit.Eccentricity) ||
       Distance - HalfDiagonal > A * (1 + Orbit.Eccentricity)) return;

    orbit_ellipse Path = MakeOrbitEllipse(Focus, Orbit);
    // Sample eccentric anomaly, not time. Limit chord error to about a quarter pixel.
    int Steps = (int)fmax(96, ceil(Pi64 * sqrt(2 * A * Camera.PixelsPerKm)));
    v2 First = WorldToScreen(Camera, Path.Point(0));
    v2 Previous = First;
    for(int I = 1; I <= Steps; ++I)
    {
        v2 P = I == Steps ? First : WorldToScreen(Camera, Path.Point(2 * Pi64 * I / Steps));
        if(fmax(P.X, Previous.X) >= 0 && fmin(P.X, Previous.X) < Buffer->Width &&
           fmax(P.Y, Previous.Y) >= 0 && fmin(P.Y, Previous.Y) < Buffer->Height)
            DrawLine(Buffer, Previous, P, 0x567D9D);
        Previous = P;
    }
}

internal void
DrawCelestialBody(game_offscreen_buffer *Buffer, camera_2d Camera, const celestial_body &Body)
{
    v2 P = WorldToScreen(Camera, Body.Position);
    real64 Radius = PlanetRadiusInPixels(Camera, Body.RadiusKm, 1.0);
    if(P.X + Radius < 0 || P.Y + Radius < 0 ||
       P.X - Radius >= Buffer->Width || P.Y - Radius >= Buffer->Height) return;

    // The disc keeps its physical scale. Only the locator and name use screen pixels.
    DrawFilledCircle(Buffer, P, Radius, Body.Color);
    if(Radius < 1) DrawSpan(Buffer, (int)round(P.Y), round(P.X), round(P.X) + 1, Body.Color);
    if(Radius < 24)
    {
        real64 Offset = fmax(16.0, Radius + 6);
        constexpr v2 Axes[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for(v2 Axis : Axes)
            DrawLine(Buffer, P + Axis * Offset, P + Axis * (Offset + 6), Body.Color);
        int Width = 12 * (int)strlen(Body.Name);
        int X = (int)round(P.X) - Width / 2;
        int Y = (int)round(P.Y) + 44;
        if(Y + 18 > Buffer->Height) Y -= 102;
        if(X >= 0 && X + Width <= Buffer->Width && Y >= 0)
        {
            for(int Row = Y - 4; Row < Y + 18; ++Row)
                DrawSpan(Buffer, Row, X - 5, X + Width + 5, 0x091522);
            DrawBitmapText(Buffer, X, Y, Body.Name, 2, Body.Color);
        }
    }
}

internal void
DrawCelestialBodies(game_offscreen_buffer *Buffer, camera_2d Camera, const celestial_system &System)
{
    // Use the same bent leaders for tight satellite groups and the inner planets.
    int Cluster = -1;
    if(AU * Camera.PixelsPerKm < 40 && InCameraView(Camera, System.Bodies[SunIndex].Position))
        Cluster = SunIndex;
    else for(int I = 0; I < SunIndex; ++I)
    {
        if(IsPlanet(I)) continue;
        int Parent = PlanetFor(I);
        real64 Pixels = Length(System.Bodies[I].Position - System.Bodies[Parent].Position) * Camera.PixelsPerKm;
        if(Pixels >= 12 && Pixels < 90 && InCameraView(Camera, System.Bodies[Parent].Position))
        {
            Cluster = Parent;
            break;
        }
    }
    v2 Focus = Cluster < 0 ? v2{} : WorldToScreen(Camera, System.Bodies[Cluster].Position);
    real64 Reach = Cluster == SunIndex ? 70 : 90;
    struct map_label { v2 Point; const celestial_body *Body; };
    map_label Labels[BodyCount];
    int Count = 0;
    for(const celestial_body &Body : System.Bodies)
    {
        if(Cluster >= 0 && (Body.Index == Cluster || (Body.Index != SunIndex &&
           FlightIndex(Registry.Links[SolarIndex(Body.Index) - 1].Parent) == Cluster)))
        {
            v2 P = WorldToScreen(Camera, Body.Position);
            if(Length(P - Focus) < Reach && InCameraView(Camera, Body.Position))
            {
                Labels[Count++] = {P, &Body};
                continue;
            }
        }
        // At solar scale a moon can share its parent's pixel and label.
        if(Body.Index != SunIndex && !IsPlanet(Body.Index))
        {
            int Parent = FlightIndex(Registry.Links[SolarIndex(Body.Index) - 1].Parent);
            if(Length(Body.Position - System.Bodies[Parent].Position) * Camera.PixelsPerKm < 12) continue;
        }
        DrawCelestialBody(Buffer, Camera, Body);
    }
    if(!Count) return;

    int Side = Focus.X < Buffer->Width / 2 ? 1 : -1;
    real64 BendX = round(Focus.X) + Side * (Reach + 12);
    int Top = (int)fmax(4, fmin(Focus.Y - 12 * Count, Buffer->Height - 24 * Count - 4.0));
    for(int Row = 0; Row < Count; ++Row)
    {
        int Y = Top + 24 * Row;
        v2 Bend = {BendX, (real64)Y + 7};
        // Take the upper tangent from this bend. Remaining markers and lower
        // bends are all below that line, so later leaders cannot cross it.
        int Best = Row;
        for(int I = Row + 1; I < Count; ++I)
        {
            v2 A = Labels[I].Point - Bend, B = Labels[Best].Point - Bend;
            real64 Order = A.Y * fabs(B.X) - B.Y * fabs(A.X);
            if(Order < 0 || (Order == 0 && fabs(A.X) < fabs(B.X))) Best = I;
        }
        map_label Label = Labels[Best];
        Labels[Best] = Labels[Row];
        Labels[Row] = Label;
        const celestial_body &Body = *Label.Body;
        v2 End = {BendX + Side * 20, Bend.Y};
        int X = (int)End.X + (Side > 0 ? 6 : -6 - 12 * (int)strlen(Body.Name));
        DrawLine(Buffer, Label.Point, Bend, Body.Color);
        DrawLine(Buffer, Bend, End, Body.Color);
        DrawBitmapText(Buffer, X, Y, Body.Name, 2, Body.Color);
    }
    for(int I = 0; I < Count; ++I)
    {
        const celestial_body &Body = *Labels[I].Body;
        DrawFilledCircle(Buffer, Labels[I].Point, fmax(2, Body.RadiusKm * Camera.PixelsPerKm), Body.Color);
    }
}

#if HANDMADE_SLOW
internal void
TestSystemView()
{
    camera_state View = {};
    ResetCamera(Earth, &View);
    game_input Input = {};
    auto &Keys = Input.Controllers[0];
    Keys.IsConnected = true;
    // Exercise the zoom clamp even when the map spans the outer planets.
    Input.WheelSteps = -128;
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 120);
    Assert(View.ViewHeightKm == MaxViewHeightKm);
    camera_2d Wide = MakeCamera(View.WorldCenter, 1920, 1080, View.ViewHeightKm);
    v2 MoonPixel = WorldToScreen(Wide, MoonAtEpoch.Position);
    Assert(MoonPixel.X > Wide.ScreenCenter.X && MoonPixel.X < 1920);
#if HANDMADE_INTERNAL
    Assert(MoonPixel.X + 36 < 1920 - DebugPanelInset);
#endif
    Assert(Length(ScreenToWorld(Wide, MoonPixel) - MoonAtEpoch.Position) < 1.e-6);

    Input.WheelSteps = 0;
    Keys.LeftShoulder = Keys.RightShoulder = {2, false};
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 120);
    Assert(View.Mode == CameraFree && View.ViewHeightKm < MaxViewHeightKm);
    uint32 Pixels[180][320] = {};
    game_offscreen_buffer Buffer = {Pixels, 320, 180, (int)sizeof(Pixels[0])};
    camera_2d Map = MakeCamera(View.WorldCenter, Buffer.Width, Buffer.Height, View.ViewHeightKm);
    for(int I = 0; I < 32; ++I)
    {
        celestial_system Sample = SystemAtTime(EarthOrbit.PeriodSeconds * I / 32);
        camera_2d MovingMap = Map;
        MovingMap.WorldCenter = Sample.Bodies[SunIndex].Position + Registry.OverviewCenter;
        for(const celestial_body &Body : Sample.Bodies)
            Assert(InCameraView(MovingMap, Body.Position));
    }
    celestial_system System = SystemAtTime(0);
    DrawCelestialBodies(&Buffer, Map, System);
    for(const celestial_body &Body : System.Bodies)
    {
        // Several bodies may share one pixel in the system overview.
        DrawCelestialBody(&Buffer, Map, Body);
        v2 P = WorldToScreen(Map, Body.Position);
        int X = (int)round(P.X), Y = (int)round(P.Y);
        Assert(X >= 0 && X < Buffer.Width && Y >= 0 && Y < Buffer.Height);
        Assert(Pixels[Y][X] == Body.Color);
    }

    Keys.LeftShoulder = Keys.RightShoulder = {};
    // Space selects the moving Moon in a close view far from its initial position.
    System = SystemAtTime(0.25 * LunarOrbit.PeriodSeconds);
    View = {System.Bodies[MoonIndex].Position, 36000, CameraFree, 0};
    Keys.Back = {2, false};
    UpdateCamera(System, &View, &Input, {}, 1.0 / 120);
    Assert(View.Mode == CameraBody && View.BodyIndex == MoonIndex);
    Keys.Back = {};
    System = SystemAtTime(0.50 * LunarOrbit.PeriodSeconds);
    UpdateCamera(System, &View, &Input, {}, 1.0 / 120);
    Assert(Length(View.WorldCenter - System.Bodies[MoonIndex].Position) == 0);

    Keys.Start = {1, true};
    UpdateCamera(System, &View, &Input, {}, 1.0 / 120);
    Assert(View.Mode == CameraBody && View.ViewHeightKm == 36000);
    Assert(Length(View.WorldCenter - Earth.Position) == 0);
}
#endif

#if HANDMADE_INTERNAL
internal void
DebugDrawFlightPlan(game_offscreen_buffer *Buffer, const game_state *State)
{
    constexpr int Top = DebugGravityBottom + 8;
    if(Buffer->Height < Top + 262) return;
    const maneuver_node &Node = State->Node;
    bool Ready = !Planner.Pending && Node.DeltaVMode == delta_v_mode::Transfer &&
                 Node.Visible() && DisplayPlan.Count > 0;
    flight_plan Plan = Ready ? DisplayPlan : ConfirmedItinerary(State);
    constexpr uint32 Gold = 0xFFD36A, Label = 0x85ABC7, White = 0xEDF6FF;
    DebugInstrumentPanel(Buffer, 14, Top, Top + 218, "FLIGHT PLAN", Gold);
    char Text[96];
    sprintf_s(Text, "%d LEG%s", Plan.Count, Plan.Count == 1 ? "" : "S");
    DrawBitmapText(Buffer, 228, Top + 12, Text, 2, Label);
    int Searching = Planner.Pending ? Planner.Progress.Leg.load() : 0;
    int First = !Ready && !Planner.Pending && Plan.Count > 2 ? Plan.Count - 2 :
                Searching > 2 ? Searching - 2 : 0;
    real64 Total = 0, Time = 0;
    for(int I = 0; I < Plan.Count; ++I)
    {
        const planned_leg &Leg = Plan.Legs[I];
        real64 Seconds = Leg.Seconds;
        if(I == 0 && Plan.Solved) Seconds = fmax(0, Seconds - (State->SimulationSeconds - Plan.StartSeconds));
        Total += Leg.DeltaVMS;
        Time += Seconds;
        if(I < First || I >= First + 2) continue;
        int Y = Top + 44 + 44 * (I - First);
        sprintf_s(Text, "%d %.8s > %.8s", I + 1, EpochSystem.Bodies[Leg.Trip.Origin].Name,
                  EpochSystem.Bodies[Leg.Trip.Destination].Name);
        DrawBitmapText(Buffer, 26, Y, Text, 2, White);
        if(I < Plan.Solved)
            sprintf_s(Text, "%7.1f M/S  %7.2f D", Leg.DeltaVMS, Seconds / 86400);
        else if(Ready && I == Plan.Solved) sprintf_s(Text, "NO FEASIBLE PLAN FOUND");
        else if(Searching == I + 1) sprintf_s(Text, "SEARCHING WINDOWS");
        else if(Leg.Trip.Destination == SunIndex) sprintf_s(Text, "RADIUS %.4f AU", Leg.Trip.TargetRadius() / AU);
        else sprintf_s(Text, "ALTITUDE %.0f KM", Leg.Trip.AltitudeKm);
        DrawBitmapText(Buffer, 26, Y + 18, Text, 2, Ready && I == Plan.Solved ? 0xFFA565 : Label);
    }
    if(Plan.Count == 1 && Plan.Solved)
    {
        sprintf_s(Text, "WAIT    %10.1f S\nTRANSIT %10.2f D", Node.Seconds, Node.ArrivalSeconds / 86400);
        DrawBitmapText(Buffer, 26, Top + 88, Text, 2, Label);
    }
    DrawSpan(Buffer, Top + 130, 26, 324, 0x284359);
    if(Ready && Plan.Solved == Plan.Count)
    {
        real64 Reserve = RemainingDeltaVMS(FuelRemaining(State)) - Total;
        sprintf_s(Text, "TOTAL   %10.1f M/S\nTIME    %10.2f D\nRESERVE %+10.1f M/S", Total, Time / 86400, Reserve);
        DrawBitmapText(Buffer, 26, Top + 140, Text, 2, White);
        DrawBitmapText(Buffer, 26, Top + 196, Reserve >= 0 ? "FEASIBLE  ESTIMATE" : "INSUFFICIENT FUEL",
                       2, Reserve >= 0 ? 0x4EDCA0 : 0xFF664B);
    }
    else
    {
        const char *Hint = Planner.Pending ? "COMPUTING FULL ROUTE" :
                           Ready ? "ROUTE INCOMPLETE" :
                           State->LegCount == ArrayCount(State->Legs) ? "PLAN FULL   M ESTIMATE" :
                           "M ESTIMATE FULL ROUTE";
        DrawBitmapText(Buffer, 26, Top + 144, Hint, 2, Ready ? 0xFFA565 : Gold);
        DrawBitmapText(Buffer, 26, Top + 172, "T BROWSE   P ADD STOP\nSHIFT P CLEAR PLAN", 2, Label);
    }
}
#endif

internal void
RenderFlightScene(game_offscreen_buffer *Buffer, const game_memory *Memory)
{
    const game_state *State = (const game_state *)Memory->PermanentStorage;
    celestial_system System = State->LegacyStaticMap ? EpochSystem : SystemAtTime(State->SimulationSeconds);
    const celestial_body &Body = System.Bodies[EarthIndex];
    const spacecraft *Ship = &State->Ship;
    const camera_state *View = &State->Camera;
    camera_2d Camera = MakeCamera(View->WorldCenter, Buffer->Width, Buffer->Height, View->ViewHeightKm);

    int Dominant = LocalBody(System, Ship->Position);
    int Frame = FrameIndex(State);
    const celestial_body &Reference = System.Bodies[Frame];
    const celestial_body *Anchor = Frame ? &Reference : nullptr;
    v2 BodyCenter = WorldToScreen(Camera, Reference.Position);
    v2 Center = WorldToScreen(Camera, Ship->Position);
    bool CompactShip = Length(Center - BodyCenter) < CompactOrbitPixels;

    ClearBuffer(Buffer, 0x050B16);
    int PanelBottom = 0;
    real64 NodeSeconds = 0;
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowGrid)
    {
        camera_2d Grid = Camera;
        Grid.WorldCenter = Grid.WorldCenter - Reference.Position;
        DebugDrawWorldGrid(Buffer, Grid);
    }
#endif
    if(!State->LegacyStaticMap)
        for(const orbit_link &Link : Registry.Links)
        {
            int Parent = FlightIndex(Link.Parent);
            bool SolarScale = Camera.PixelsPerKm * EarthOrbit.SemiMajorKm < Buffer->Width;
            if(Parent == SunIndex ? SolarScale : Link.Orbit.SemiMajorKm * Camera.PixelsPerKm >= 12)
                DrawBodyOrbit(Buffer, Camera, System.Bodies[Parent].Position, Link.Orbit);
        }
#if HANDMADE_INTERNAL
    int Detail = TransferSelected(State) ? Route(State).Destination :
                 View->Mode == CameraBody && View->BodyIndex < BodyCount ? View->BodyIndex : Frame;
    if(!TransferSelected(State) && IsPlanet(Detail))
    {
        for(int I = 0; I < SunIndex; ++I)
            if(Registry.Links[SolarIndex(I) - 1].Parent == SolarIndex(Detail) &&
               InCameraView(Camera, System.Bodies[I].Position))
            {
                Detail = I;
                break;
            }
    }
    if(Detail == EarthIndex) Detail = TransferSelected(State) ? Route(State).Origin : MoonIndex;
    if(Detail == SunIndex || Camera.PixelsPerKm * Registry.Links[SolarIndex(Detail) - 1].Orbit.SemiMajorKm < 12)
        Detail = EarthIndex;
    const celestial_body &Satellite = System.Bodies[Detail];
    const orbit_link &Link = Registry.Links[SolarIndex(Detail) - 1];
    const celestial_body &ParentBody = System.Bodies[FlightIndex(Link.Parent)];
    if(Buffer->DebugShowHUD) DebugDrawBodySeparation(Buffer, Camera, ParentBody, Satellite);
    const debug_conservation *Stats = DebugConservationStorage(Memory);
    bool ShowDiagnostics = Buffer->DebugShowHUD && Stats && DebugMatchesShip(*Stats, *Ship);
    const celestial_body &Local = System.Bodies[State->Node.IsHohmann() ? State->Node.ReferenceIndex : Dominant];
    real64 StartKm = Length(Ship->Position - Local.Position);
    real64 TargetKm = Local.RadiusKm + HohmannAltitude(State);
    real64 Hill = SatelliteHillKm(Local.Index);
    bool OutsideHill = Hill > 0 && TargetKm >= Hill;
    // The reference orbit and plan are available even before the first physics tick.
    bool ShowTransfer = Buffer->DebugShowHUD;
    PanelBottom = ShowTransfer ? DebugTransferBottom : DebugInstrumentsBottom;
    maneuver_node Node = Buffer->DebugShowHUD ? State->Node : maneuver_node{};
    // Transfer previews already have a cached burn. Plot just one parking orbit.
    if(!Node.Held && !Node.IsTransfer()) NodeSeconds = Node.Seconds;
    bool ShowBudget = DebugShowBudget(Node, Buffer->Height);
    if(Node.Visible()) PanelBottom = ShowBudget ? DebugBudgetBottom : DebugNodeBottom;
    else if(Buffer->Height >= DebugNodeTop + 36) PanelBottom = DebugNodeTop + 36;
    if(ShowTransfer && !TransferSelected(State) && !DraftingStop(State) && !OutsideHill)
        DrawCircle(Buffer, WorldToScreen(Camera, Local.Position), TargetKm * Camera.PixelsPerKm, 0xFFD36A);
#endif
    // Draw the history backward from the ship to the oldest sample.
    const flight_trail &Trail = State->Trail;
    constexpr int Capacity = ArrayCount(Trail.Points);
    v2 Previous = Center;
    for(int I = 0; I < Trail.Count; ++I)
    {
        int Index = (Trail.Next + Capacity - 1 - I) % Capacity;
        v2 Point = WorldToScreen(Camera, Anchor ? Anchor->Position + Trail.Points[Index] : Trail.Points[Index]);
        DrawLine(Buffer, Previous, Point, 0xE3A550);
        Previous = Point;
    }
    // Draw over the trail so both paths remain visible on a circular orbit.
    flight_prediction Path;
    if(State->Crashed)
    {
        DrawCelestialBodies(Buffer, Camera, System);
        DrawCircle(Buffer, Center, 12, 0xFF664B);
        DrawBitmapText(Buffer, Buffer->Width / 2 - 198, 70, "COLLISION   Z TO RESET", 3, 0xFF664B);
        return;
    }
    transfer_route Trip = Route(State);
    bool Solar = TransferSelected(State) && Trip.Destination == SunIndex;
    if(Solar)
        DrawCircle(Buffer, WorldToScreen(Camera, System.Bodies[SunIndex].Position),
                   Trip.TargetRadius() * Camera.PixelsPerKm, 0xD5A342);
    bool Transit = State->Node.IsTransfer() && State->Node.Pilot == pilot_mode::Complete;
    // The long Earth approach horizon is only needed after departure.
    int PredictionTarget = !Transit && Trip.Destination == EarthIndex ? MoonIndex : Trip.Destination;
    PredictFlight(Body, &Path, *Ship, NodeSeconds, FlightEpoch(State), Anchor, false, PredictionTarget, Transit, false, 0, true);
#if HANDMADE_INTERNAL
    if(!Node.Held) UpdateNodeDeltaV(Body, &Node, Path, FlightEpoch(State));
    bool Capture = Node.DeltaVMode == delta_v_mode::Capture;
    bool Transfer = Node.IsTransfer();
    maneuver_preview Preview = Node.Held || Capture || Transfer ? Node.Original :
                               PreviewNode(Body, Path, Node, FuelRemaining(State), FlightEpoch(State));
    real64 PlannedSeconds = 0;
    transfer_encounter Approach = PredictionTarget != Trip.Destination ? transfer_encounter{} : Encounter(Path, 0, Trip.Destination);
    real64 Offset = Node.Seconds + (Transfer ? Preview.BurnSeconds * 0.5 : 0);
    bool ShowNode = Preview.Valid && Node.Pilot != pilot_mode::Complete && Node.Pilot != pilot_mode::Cancelled;
    bool Planet = TransferSelected(State) && PlanetTransfer(Trip);
    if((ShowNode || ((Solar || Planet) && Transit && Node.ArrivalSeconds + Node.Seconds > 0 && Transfer)) && Node.DeltaVMS != 0)
    {
        transfer_encounter Planned = {};
        PlannedSeconds = DrawManeuverPath(Body, Buffer, Camera, &Preview, FlightEpoch(State, Offset), &Planned, Offset, Anchor, Transfer, Transfer ? Trip.Destination : MoonIndex,
                                           Solar && Transfer ? Trip.TargetRadius() : 0, Planet && Transfer ? Node.ArrivalSeconds : 0, Node.Held);
        if(Anchor) Preview.After.Position = Anchor->Position + (Preview.After.Position -
            SystemAtTime(State->SimulationSeconds + Offset).Bodies[Frame].Position);
        if(Transfer) Approach = Planned;
    }
#endif
    Previous = Center;
    real64 Phase = 0;
    for(int I = 0; I < Path.Count; ++I)
    {
        v2 Point = WorldToScreen(Camera, Path.Points[I]);
        DrawLine(Buffer, Previous, Point, 0x58E5F5, Phase);
        Phase += Length(Point - Previous);
        Previous = Point;
    }
    DrawCelestialBodies(Buffer, Camera, System);
    DrawOrbitMarker(Buffer, Camera, BodyCenter, Path.Pe, "Pe", 0xFFD36A, PanelBottom);
    DrawOrbitMarker(Buffer, Camera, BodyCenter, Path.Ap, "Ap", 0xC3A0FF, PanelBottom);
    if(Path.Impact) DrawFilledCircle(Buffer, Previous, 4.0, 0xFF664B);

#if HANDMADE_INTERNAL
    if(ShowNode)
        DebugDrawNodeMarker(Buffer, WorldToScreen(Camera, Preview.After.Position), Preview);
    real64 AccelMS2 = ShowDiagnostics ? Stats->EngineAccelMS2 : 0.0;
    v2 Forward = ShipForward(Ship->Rotation);
    v2 ThrustDirection = {};
    if(AccelMS2 != 0)
    {
        ThrustDirection = Forward * (AccelMS2 > 0 ? 1.0 : -1.0);
        DebugDrawThrustArrow(Buffer, Center, ThrustDirection);
    }
#endif

    // The velocity indicator stays independent of the ship's heading.
    v2 Direction = NormalizeOrZero(Ship->Velocity - Reference.Velocity);
    v2 Tip = Center + v2{Direction.X, -Direction.Y} * (CompactShip ? 16.0 : 36.0);
    DrawLine(Buffer, Center, Tip, 0x4EDCA0);

    real64 Size = CompactShip ? 4.0 : 8.0;
    v2 Nose = ShipVertexToScreen(Center, {0, Size}, Ship->Rotation);
    v2 Left = ShipVertexToScreen(Center, {-Size, -Size}, Ship->Rotation);
    v2 Right = ShipVertexToScreen(Center, {Size, -Size}, Ship->Rotation);
    DrawFilledTriangle(Buffer, Nose, Left, Right, 0xFFFFFF);
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowGrid) DebugDrawScaleBar(Buffer, Camera);
    if(Buffer->DebugShowHUD)
    {
        const char *CameraName = View->Mode == CameraShip ? "SHIP" : "FREE";
        if(View->Mode == CameraBody && View->BodyIndex < ArrayCount(System.Bodies))
            CameraName = System.Bodies[View->BodyIndex].Name;
        DebugDrawFlightHUD(Buffer, Ship, CameraName, Reference);
        if(!State->LegacyStaticMap)
        {
            DebugDrawGravity(Buffer, Body, System.Sources(), Ship->Position, Path.Duration(), PlannedSeconds,
                             System.Bodies[System.DominantBody(Ship->Position)].Name);
            if(State->LegCount &&
               (!Node.Visible() || (DisplayPlan.Count && Node.DeltaVMode == delta_v_mode::Transfer &&
                Node.FiredSeconds == 0 && Node.Pilot != pilot_mode::Cancelled &&
                Node.Pilot != pilot_mode::TooLate && (Node.Pilot != pilot_mode::Blocked || !DisplayPlan.Solved))))
                DebugDrawFlightPlan(Buffer, State);
            else if(InCameraView(Camera, Satellite.Position))
                DebugDrawSatelliteOrbit(Buffer, Satellite, ParentBody, Link.Orbit, State->SimulationSeconds);
        }
        char FrameLabel[32];
        sprintf_s(FrameLabel, "Y %s%.9s", State->DisplayFrame ? "" : "AUTO ", Reference.Name);
        DebugDrawOrbitHUD(Buffer, *Ship, Reference, FrameLabel);
        if(ShowDiagnostics && !Anchor) DebugDrawConservation(Buffer, *Stats);
        int PanelX = Buffer->Width - DebugPanelInset;
        if(PanelX >= 350)
        {
            real64 FuelKg = FuelRemaining(State);
            debug_engine_readout Info = {DryMassKg + FuelKg, AccelMS2, FuelKg, FuelCapacityKg,
                                         FuelFlowKgPerSecond(MaxThrustN), RemainingDeltaVMS(FuelKg)};
            DebugDrawEngine(Buffer, PanelX, Info);
            DebugDrawFuel(Buffer, PanelX, Info);
            DebugDrawDirection(Buffer, PanelX, Forward, Direction, ThrustDirection);
            bool Draft = DraftingStop(State) && !Planner.Pending;
            bool Indirect = TransferSelected(State) && TargetIndex(State->Target) != Trip.Destination;
            if(Draft || (Indirect && !Node.Visible() && !Planner.Pending))
            {
                transfer_route Request = RequestedTrip(State);
                const celestial_body &From = System.Bodies[Request.Origin];
                char Text[128];
                constexpr uint32 Gold = 0xFFD36A;
                int X = PanelX + 12;
                if(Request.Destination < 0)
                {
                    sprintf_s(Text, "T %.9s > ...", From.Name);
                    DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, Text, Gold);
                    DrawBitmapText(Buffer, X, 560, "T SELECT NEXT TARGET", 2, 0xEDF6FF);
                    DrawBitmapText(Buffer, X, 652, "M ESTIMATE FULL ROUTE", 2, 0x4EDCA0);
                    DrawBitmapText(Buffer, X, 676, "SHIFT P CLEAR PLAN", 2, 0x85ABC7);
                }
                else
                {
                    const celestial_body &To = System.Bodies[Request.Destination];
                    sprintf_s(Text, "T %.9s > %.9s", From.Name, To.Name);
                    DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, Text, Gold);
                    bool ToSun = Request.Destination == SunIndex;
                    if(ToSun) sprintf_s(Text, "TARGET RADIUS %7.4f AU", Request.TargetRadius() / AU);
                    else sprintf_s(Text, "TARGET ALT %8.0f KM", Request.AltitudeKm);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                    real64 Range = Length(From.Position - To.Position);
                    if(Range >= AU / 100) sprintf_s(Text, "SEPARATION %8.4f AU", Range / AU);
                    else sprintf_s(Text, "SEPARATION %8.0f KM", Range);
                    DrawBitmapText(Buffer, X, 580, Text, 2, 0xEDF6FF);
                    if(Request.BeyondSatelliteHill())
                        DrawBitmapText(Buffer, X, 606, "OUTSIDE HILL SPHERE", 2, 0xFFA565);
                    else if(Indirect)
                    {
                        sprintf_s(Text, "VIA %.9s", System.Bodies[Trip.Destination].Name);
                        DrawBitmapText(Buffer, X, 606, Text, 2, Gold);
                    }
                    DrawBitmapText(Buffer, X, 652, Draft ? "P ADD STOP   M ESTIMATE" : "P ADD STOP   M PLAN LEG", 2, 0x4EDCA0);
                    DrawBitmapText(Buffer, X, 676, ToSun ? "[ ] 0.01 AU   SHIFT FINE" : "[ ] ALT KM  SHIFT FINE", 2, 0x85ABC7);
                }
            }
            else if(TransferSelected(State))
            {
                constexpr uint32 Gold = 0xFFD36A;
                const celestial_body &Target = System.Bodies[Trip.Destination];
                real64 Range = Length(Ship->Position - Target.Position);
                bool Near = InCaptureRange(System, State, Trip);
                char Title[36];
                sprintf_s(Title, "T %.9s > %.9s", System.Bodies[Trip.Origin].Name, Target.Name);
                DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, Title, Gold);
                int X = PanelX + 12;
                char Text[160];
                if(Solar)
                {
                    sprintf_s(Text, "TARGET RADIUS %7.4f AU\nCURRENT       %7.4f AU", Trip.TargetRadius() / AU, Range / AU);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                    if(Transfer && Node.Original.Valid && Node.ArrivalSeconds + Node.Seconds > 0)
                    {
                        int Seconds = (int)(Node.ArrivalSeconds + Node.Seconds);
                        sprintf_s(Text, "ETA %3dD %02d:%02d:%02d", Seconds / 86400, Seconds / 3600 % 24,
                                  Seconds / 60 % 60, Seconds % 60);
                    }
                    else if(Near)
                        sprintf_s(Text, "ECCENTRICITY %.6f", MeasureOrbit(Target, *Ship).Eccentricity);
                    else
                    {
                        const char *Issue = DepartureIssue(State, Trip);
                        sprintf_s(Text, "%s", Issue ? Issue : "EARTH ESCAPE READY");
                    }
                    DrawBitmapText(Buffer, X, 603, Text, 2, Gold);
                }
                else if(Near)
                {
                    orbit_info ArrivalOrbit = MeasureOrbit(Target, *Ship);
                    sprintf_s(Text, "ALTITUDE %10.1f KM\nSPEED    %10.1f M/S", Range - Target.RadiusKm,
                              Length(Ship->Velocity - Target.Velocity) * 1000);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                    if(ArrivalOrbit.Bound)
                        sprintf_s(Text, "     PE %10.1f KM\n     AP %10.1f KM",
                                  ArrivalOrbit.PeriapsisKm - Target.RadiusKm, ArrivalOrbit.ApoapsisKm - Target.RadiusKm);
                    else sprintf_s(Text, "UNBOUND\nFLYBY WITHOUT BRAKING");
                    DrawBitmapText(Buffer, X, 603, Text, 2, Gold);
                }
                else
                {
                    if(Planet) sprintf_s(Text, "TARGET ALT %8.0f KM\nRANGE      %8.4f AU", Trip.AltitudeKm, Range / AU);
                    else sprintf_s(Text, "TARGET ALT %8.0f KM\nRANGE      %8.0f KM", Trip.AltitudeKm, Range);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                }
                if(!Near && Approach.Seconds > 0)
                {
                    int T = (int)Approach.Seconds;
                    sprintf_s(Text, "FLYBY ALT %9.1f KM\nETA   %2dD %02d:%02d:%02d", Approach.Height,
                              T / 86400, T / 3600 % 24, T / 60 % 60, T % 60);
                    if(!Solar) DrawBitmapText(Buffer, X, 603, Text, 2, Gold);
                    v2 P = WorldToScreen(Camera, Anchor ? Anchor->Position + Approach.Position - SystemAtTime(State->SimulationSeconds + Approach.Seconds).Bodies[Frame].Position : Approach.Position);
                    if(P.X > 350 && P.X < PanelX - 16 && P.Y > 32 && P.Y < Buffer->Height - 16)
                    {
                        DrawCircle(Buffer, P, 13, Gold);
                        DrawBitmapText(Buffer, (int)P.X - 42, (int)P.Y - 32, "ARRIVAL", 2, Gold);
                    }
                }
                else if(!Near && !Solar)
                {
                    const char *Issue = DepartureIssue(State, Trip);
                    DrawBitmapText(Buffer, X, 603, Issue ? Issue : "PARKING ORBIT READY", 2, Issue ? 0xFFA565 : 0x85ABC7);
                }
                const char *Hint = Trip.BeyondSatelliteHill() ? "OUTSIDE HILL SPHERE" :
                    Node.Cruising ? "AUTO COAST  ENTER STOP" :
                    Node.DeltaVMode == delta_v_mode::Correction && !Node.Held ? "ENTER CORRECT   M SKIP" :
                    Capture && Node.Automatic() ? "CIRCULARIZE  ENTER STOP" :
                    Solar && Near && Transfer && Node.Pilot == pilot_mode::Complete ? "M PLAN CIRCULARIZATION" :
                    Solar && Capture && Node.Pilot == pilot_mode::Complete ? "SOLAR ORBIT   M CLEAR" :
                    Node.Automatic() ? "TRANSFER  ENTER CANCEL" :
                    Node.Pilot == pilot_mode::Blocked ? "CHECK ORBIT / FUEL" :
                    Near && !Node.Visible() && MeasureOrbit(Target, *Ship).Bound && MeasureOrbit(Target, *Ship).Eccentricity < 0.02 ? "RMB PLAN MANEUVER" :
                    Near && (!Node.Visible() || (Transfer && Node.Pilot == pilot_mode::Complete)) ? "M PLAN CAPTURE" :
                    Node.Held ? "M CLEAR" :
                    Node.Visible() ? "ENTER CONFIRM   M CLEAR" :
                    State->LegCount && State->Legs[State->LegCount - 1].Target == State->Target ?
                        "IN PLAN   M ESTIMATE" :
                    State->LegCount ? "P ADD STOP   M ESTIMATE" : "P ADD TO PLAN   M DIRECT";
                if(Planner.Pending)
                {
                    int Window = Planner.Progress.Window.load();
                    if(Planner.Confirmed) sprintf_s(Text, "CONFIRMED   M CANCEL");
                    else if(Planner.Progress.Leg.load() > 1)
                        sprintf_s(Text, "SEARCH LEG %d   M STOP", Planner.Progress.Leg.load());
                    else if(Solar && Window > 0)
                        sprintf_s(Text, "ESCAPE SCAN %d   M STOP", Window);
                    else if(Planet && Window > 0)
                        sprintf_s(Text, "AIM PASS %d   M STOP", Window);
                    else if(Window > 0)
                        sprintf_s(Text, "PLAN %d  ORBIT %d/%d  M STOP", 1 + (Window - 1) / DepartureWindows,
                                  1 + (Window - 1) % DepartureWindows, DepartureWindows);
                    else sprintf_s(Text, "PLANNING   M STOP");
                    Hint = Text;
                }
                DrawBitmapText(Buffer, X, 652, Hint, 2, 0x4EDCA0);
                DrawBitmapText(Buffer, X, 676, Solar ? "[ ] 0.01 AU   SHIFT FINE" :
                               Near ? "T TARGET   Q+E OVERVIEW" : "[ ] ALT KM  SHIFT FINE", 2, 0x85ABC7);
            }
            else if(Frame == SunIndex && Dominant != SunIndex && !Node.Visible())
            {
                DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, "SOLAR FRAME", 0xFFD36A);
                DrawBitmapText(Buffer, PanelX + 12, 560,
                               "Y CYCLE FRAME\nSHIFT Y AUTO FRAME\nQ+E SYSTEM OVERVIEW\nF LOCAL SYSTEM\nSPACE FOCUS BODY", 2, 0xEDF6FF);
            }
            else if(ShowTransfer && OutsideHill)
            {
                DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, "HOHMANN", 0xFFD36A);
                char Text[128];
                sprintf_s(Text, "OUTSIDE HILL SPHERE\nALTITUDE %.0f KM\nLIMIT %.1f KM\n[ ] ADJUST ALTITUDE",
                          HohmannAltitude(State), Hill - Local.RadiusKm);
                DrawBitmapText(Buffer, PanelX + 12, 560, Text, 2, 0xFFA565);
            }
            else if(ShowTransfer)
            {
                hohmann_transfer Plan = PlanHohmann(StartKm, TargetKm, Local.Mu,
                                                    DryMassKg, FuelKg, ExhaustVelocityMS, MaxThrustN);
                DebugDrawTransfer(Buffer, PanelX, Plan, StartKm - Local.RadiusKm, HohmannAltitude(State), Node);
            }
            DebugDrawManeuver(Buffer, PanelX, Node, Preview, HohmannAltitude(State), System.Bodies[Node.ReferenceIndex].Name);
            if(ShowBudget)
                DebugDrawBudget(Buffer, PanelX, Node.DeltaVMS, Approach.CaptureMS, RemainingDeltaVMS(FuelKg));
        }
    }
#endif
}

#include "handmade_cockpit.h"

// Use the last displayed positions and camera before advancing time or recentering.
internal void
CycleVisibleFrame(game_state *State, bool Cockpit)
{
    const celestial_system System = SystemAtTime(State->SimulationSeconds);
    bool Visible[BodyCount] = {};
    if(Cockpit)
    {
        const spacecraft &Ship = State->Ship;
        v2 F = ShipForward(Ship.Rotation);
        cockpit::apparent_body View[BodyCount];
        int Count = cockpit::VisibleBodies(View, System, Ship.Position, F, {-F.Y, F.X},
                                           {cos(State->Roll), sin(State->Roll)});
        for(int I = 0; I < Count; ++I) Visible[View[I].Id] = true;
    }
    else
    {
        const camera_state &Camera = State->Camera;
        camera_2d View = MakeCamera(Camera.WorldCenter, GameViewWidth, GameViewHeight, Camera.ViewHeightKm);
        for(int I = 0; I < BodyCount; ++I)
            Visible[I] = InCameraView(View, System.Bodies[I].Position);
    }

    // Keep the existing body order. No alternative leaves automatic mode and tracking intact.
    int Current = FrameIndex(State);
    for(int Step = 1; Step < BodyCount; ++Step)
    {
        int Index = (Current + Step) % BodyCount;
        if(Visible[Index])
        {
            State->DisplayFrame = (uint8)(Index + 1);
            return;
        }
    }
}

extern "C" __declspec(dllexport)
GAME_INITIALIZE(GameInitialize)
{
    Assert(sizeof(game_state) <= Memory->PermanentStorageSize);

    game_state *GameState = (game_state *)Memory->PermanentStorage;
    if(!Memory->IsInitialized)
    {
#if HANDMADE_SLOW
        TestFlightVectors();
        TestCelestialBody();
        TestOrbitReadout();
        TestHohmannTransfer();
        TestLocalHohmann();
        TestSatelliteSystems();
        TestAutopilot();
#if HANDMADE_INTERNAL
        TestManeuver();
        TestMapPrediction();
#endif
        TestEngineThrust();
        TestFuelConsumption();
        TestRemainingDeltaV();
        TestThrustControls();
        TestConservation();
        TestTimeWarp();
        TestSolarOrbit();
        TestLunarOrbit();
        TestBodyRegistry();
        TestMultiBodyFlight();
        TestLunarGravity();
        TestLunarPrediction();
        TestLunarFlightControls();
        TestTransferWorker();
        TestTransferSearch();
        TestSolarDestination();
        TestPlanSelection();
        TestPlanetTransfers();
        TestTransferControls();
        TestRegisteredFrames();
        TestMoonFrame();
        TestTransferPrediction();
        TestFlightPrediction();
        TestOrbitIntegrators();
        TestCamera();
        TestCameraControls();
        TestCameraTargetCycle();
        TestSystemView();
        TestDrawing();
        cockpit::TestViewport();
        cockpit::TestTerminal();
        TestShipRotation();
        TestCockpitRoll();
#endif
#if HANDMADE_INTERNAL
        const char *Filename = __FILE__;

        debug_read_file_result File = Memory->DEBUGPlatformReadEntireFile(Filename);
        if(File.Contents)
        {
            Memory->DEBUGPlatformWriteEntireFile("test.out", // root D:/GameDevLearning/handmadehero/data
                                                 File.ContentsSize, File.Contents);

            Memory->DEBUGPlatformFreeFileMemory(File.Contents);
        }
#endif

        GameState->ToneHz = 0;
        GameState->FuelUsedKg = 0;
        GameState->Ship = MakeInitialShip(PrimaryBody);
        GameState->Roll = 0;
        GameState->ThrustN = 0;
        ResetCamera(PrimaryBody, &GameState->Camera);
        GameState->Node = {};
        GameState->WaitForWarpRelease = false;
        GameState->SimulationSeconds = 0;
        GameState->LegacyStaticMap = false;
        GameState->Target = 0;
        GameState->LegCount = 0;
        GameState->ArrivalSetting = 0;
        GameState->DisplayFrame = 0;

        Memory->IsInitialized = true;
    }
}

extern "C" __declspec(dllexport)
GAME_UPDATE(GameUpdate)
{
    Assert(Memory->IsInitialized);
    Assert((&Input->Controllers[0].Terminator - &Input->Controllers[0].Buttons[0]) == (ArrayCount(Input->Controllers[0].Buttons)));
#if HANDMADE_INTERNAL
    // Both flight and camera now read the tail missing from a pre-V4 host.
    game_input CompatibleInput;
    if(Memory->PlatformMemorySize != sizeof(game_memory))
    {
        memcpy(&CompatibleInput, Input, offsetof(game_input, Maneuver));
        CompatibleInput.Maneuver = {};
        Input = &CompatibleInput;
    }
#endif
    game_state *GameState = (game_state *)Memory->PermanentStorage;
    uint8 Version = Input->Maneuver.PlaybackVersion;
    GameState->LegacyStaticMap = Version && Version < 7;
    // A hot reload can remove a configured body while a node is armed.
    if(GameState->Target > BodyCount || GameState->DepartureIndex >= BodyCount ||
       GameState->Node.ReferenceIndex >= BodyCount)
    {
        GameState->Target = GameState->DepartureIndex = 0;
        GameState->Node = {};
    }
    if(GameState->DisplayFrame > BodyCount)
    {
        GameState->DisplayFrame = 0;
        GameState->Trail = {};
    }
    int PreviousFrame = FrameIndex(GameState);
    real64 PreviousTime = GameState->SimulationSeconds;
    bool WasCruising = GameState->Node.Cruising;
    UpdateFlight(PrimaryBody, GameState, Input, DeltaTime, Memory);
    if(GameState->Node.DeltaVMode != delta_v_mode::Transfer || !GameState->Node.Visible())
        DisplayPlan = {};
    celestial_system System = GameState->LegacyStaticMap ? EpochSystem : SystemAtTime(GameState->SimulationSeconds);
    int Frame = FrameIndex(GameState);
    camera_state &Camera = GameState->Camera;
    const celestial_body &Focus = System.Bodies[Frame];
    if(Camera.Mode == CameraFree && Camera.BodyIndex && Camera.BodyIndex < BodyCount &&
       (Camera.BodyIndex == SunIndex || (Frame == PreviousFrame && Camera.BodyIndex == (uint32)Frame)))
    {
        int Tracking = Camera.BodyIndex;
        Camera.WorldCenter = Camera.WorldCenter + (System.Bodies[Tracking].Position -
                                                   SystemAtTime(PreviousTime).Bodies[Tracking].Position);
    }
    UpdateCamera(System, &Camera, Input, GameState->Ship.Position, DeltaTime);
    if(!Version && Input->Maneuver.ToggleFrame == ShowLocalSystem)
    {
        int Index = Camera.Mode == CameraBody ? (int)Camera.BodyIndex : Frame;
        FramePlanetSystem(System, &Camera, Index);
        return;
    }
    // Manual frame changes keep the current scale, including Sun -> Earth.
    if(!Version && Frame != PreviousFrame && GameState->DisplayFrame &&
       (Input->Maneuver.ToggleFrame == CycleMapFrame || Input->Maneuver.ToggleFrame == CycleCockpitFrame))
    {
        GameState->Trail.Next = GameState->Trail.Count = 0;
        Camera.Mode = CameraBody;
        Camera.BodyIndex = Frame;
        Camera.WorldCenter = Focus.Position;
        return;
    }
    if(Frame && Camera.Mode == CameraFree && Length(Camera.WorldCenter - Focus.Position) < BodyRange(Frame))
        Camera.BodyIndex = Frame;
    if(!Version && Input->Maneuver.TargetAction == CycleTarget && TransferSelected(GameState) &&
       PlanetTransfer(Route(GameState)) && Frame == SunIndex)
    {
        if(Frame != PreviousFrame) GameState->Trail.Next = GameState->Trail.Count = 0;
        FrameSolarTransfer(System, &Camera, Route(GameState));
        return;
    }
    if(!Version && (Input->Maneuver.TargetAction == CycleTarget || Input->Maneuver.AltitudeStepKm || Frame != PreviousFrame) &&
       SolarGoal(GameState) && Route(GameState).Destination == SunIndex && Frame == SunIndex)
    {
        if(Frame != PreviousFrame) GameState->Trail.Next = GameState->Trail.Count = 0;
        FrameSolarTransfer(System, &Camera, Route(GameState));
        return;
    }
    if(Frame != PreviousFrame)
    {
        GameState->Trail.Next = GameState->Trail.Count = 0;
        if(Frame == SunIndex)
        {
            FrameCelestialBodies(System, &Camera, true, false);
            return;
        }
        if(PreviousFrame == SunIndex && Camera.BodyIndex == SunIndex && !Frame)
        {
            FramePlanetSystem(System, &Camera, EarthIndex);
            return;
        }
        if(GameState->DisplayFrame) return;
        if(Frame)
        {
            Camera.Mode = CameraBody;
            Camera.BodyIndex = Frame;
            Camera.WorldCenter = Focus.Position;
            Camera.ViewHeightKm = fmin(MaxViewHeightKm, fmax(9000.0, 2.4 * Length(GameState->Ship.Position - Focus.Position)));
        }
        else FramePlanetSystem(System, &Camera, EarthIndex);
    }
    else if(WasCruising && !GameState->Node.Cruising && !GameState->DisplayFrame &&
            Frame != SunIndex && TransferSelected(GameState) && Route(GameState).Destination == Frame &&
            Length(GameState->Ship.Position - Focus.Position) < BodyRange(Frame))
    {
        Camera.Mode = CameraBody;
        Camera.BodyIndex = Frame;
        Camera.WorldCenter = Focus.Position;
        Camera.ViewHeightKm = fmax(Frame ? 9000.0 : 36000.0, 2.4 * Length(GameState->Ship.Position - Focus.Position));
    }
    else if(!Version && Input->Maneuver.TargetAction == CycleTarget && TransferSelected(GameState))
    {
        if(Route(GameState).Destination == SunIndex || PlanetTransfer(Route(GameState)))
            FrameCelestialBodies(System, &Camera, true, false);
        else FramePlanetSystem(System, &Camera, Route(GameState).Destination);
    }
}

extern "C" __declspec(dllexport)
GAME_RENDER(GameRender)
{
    if(Buffer->CockpitPage == 1 &&
       Buffer->Width == GameViewWidth && Buffer->Height == GameViewHeight)
        cockpit::Render(Buffer, Memory);
    else RenderFlightScene(Buffer, Memory);
}
