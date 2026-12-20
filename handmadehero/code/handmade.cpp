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

// Scenario data stays outside game_state so recordings contain no DLL pointers.
enum { EarthIndex, MoonIndex, BodyCount };
struct celestial_system
{
    celestial_body Bodies[BodyCount];
};

// NASA Moon Fact Sheet, mean elements. Use a planar, fixed ellipse without precession.
// Start at eccentric anomaly pi/2 and rotate the apsides to retain the old +X start.
constexpr real64 LunarSemiMajorKm = 384400.0;
constexpr real64 LunarEccentricity = 0.0549;
const body_orbit LunarOrbit = {
    LunarSemiMajorKm, LunarEccentricity, 27.32166 * 86400.0,
    -acos(-LunarEccentricity), Pi64 / 2 - LunarEccentricity
};
constexpr celestial_system EpochSystem = {{
    {{0, 0},                {0, 0}, 6371.0, 398600.435507, "EARTH", 0x2988D8},
    {{LunarSemiMajorKm, 0}, {0, 0}, 1737.4,   4902.800,    "MOON",  0xD4D9E2},
}};
constexpr const celestial_body &Earth = EpochSystem.Bodies[EarthIndex];
constexpr const celestial_body &MoonAtEpoch = EpochSystem.Bodies[MoonIndex];

// The clock is the only evolving orbital state. Evaluate the same snapshot in update and render.
internal celestial_system
SystemAtTime(real64 Seconds)
{
    celestial_system System = EpochSystem;
    EvaluateBodyOrbit(&System.Bodies[MoonIndex], Earth, LunarOrbit, Seconds);
    return System;
}

// The primary defines the map frame and instantaneous two-body orbit readouts.
constexpr const celestial_body &PrimaryBody = Earth;
constexpr real64 MinViewHeightKm = 1125.0;
constexpr real64 MaxViewHeightKm = 864000.0; // Leave room for the instrument panels at 16:9.
constexpr real64 CompactOrbitPixels = 32.0;

enum class integrator
{
    ExplicitEuler,
    SemiImplicitEuler,
    VelocityVerlet,
};
constexpr integrator FlightIntegrator = integrator::VelocityVerlet;
constexpr real64 MaxTurnRate = Pi64 / 4.0; // radians per second
constexpr real64 DryMassKg = 6000.0;
constexpr real64 FuelCapacityKg = 8000.0;
constexpr real64 MaxThrustN = 800000.0;
constexpr real64 SpecificImpulseSeconds = 2560.0;
constexpr real64 StandardGravityMS2 = 9.80665;
constexpr real64 ExhaustVelocityMS = SpecificImpulseSeconds * StandardGravityMS2;
static_assert(DryMassKg > 0 && FuelCapacityKg >= 0 && MaxThrustN >= 0 && SpecificImpulseSeconds > 0);
constexpr real64 InitialOrbitRadiusKm = 7000.0;
constexpr real64 TransferTargetRadiusKm = 10000.0;
constexpr int KeyboardWarp[] = {1000, 5000, 10000};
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
        // Keep the entire lunar orbit in view as the Moon moves, even after the keys are released.
        Camera->WorldCenter = MakeOrbitEllipse(Earth.Position, LunarOrbit).Center;
        Camera->ViewHeightKm = fmin(MaxViewHeightKm, 2 * LunarOrbit.SemiMajorKm / 0.90);
        return;
    }
    v2 Low = PrimaryBody.Position, High = Low;
    for(const celestial_body &Body : System.Bodies)
    {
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

// Live and predicted flight sample the secondary at both ends of each step.
struct gravity_step
{
    const celestial_body *Start, *End;
};

internal void
IntegrateFlight(const celestial_body &Body, spacecraft *Ship, real64 Seconds,
                integrator Method, v2 Engine = {}, gravity_step Secondary = {})
{
    auto AccelerationAt = [&](v2 Position, const celestial_body *Source)
    {
        v2 Gravity = GravityAt(Body, Position);
        if(Source) Gravity = Gravity + ThirdBodyAcceleration(*Source, Body.Position, Position);
        return Gravity + Engine;
    };
    v2 Acceleration = AccelerationAt(Ship->Position, Secondary.Start);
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
            Ship->Velocity = MidVelocity + AccelerationAt(Ship->Position, Secondary.End) * HalfStep;
        } break;
    }
}

// Return false on contact so a fast-forward update can stop immediately.
internal bool
StepFlight(const celestial_body &Body, spacecraft *Ship, real64 Seconds, v2 Engine = {},
           gravity_step Secondary = {})
{
    v2 Velocity = Ship->Velocity - Body.Velocity;
    if(OnBodySurface(Body, Ship->Position) && Dot(Velocity, Velocity) == 0.0)
        return false;

    IntegrateFlight(Body, Ship, Seconds, FlightIntegrator, Engine, Secondary);
    v2 Relative = Ship->Position - Body.Position;
    if(Length(Relative) <= Body.RadiusKm)
    {
        Ship->Position = Body.Position + NormalizeOrZero(Relative) * Body.RadiusKm;
        Ship->Velocity = Body.Velocity;
        return false;
    }

    return true;
}

struct flight_epoch
{
    bool LunarGravity;
    real64 Seconds;
};

internal flight_epoch
FlightEpoch(const game_state *State, real64 Offset = 0)
{
    return {!State->LegacyStaticMap, State->SimulationSeconds + Offset};
}

// Copying this cursor lets a partial step sample a node without changing the
// trajectory. Reuse the previous endpoint for the next full Verlet step.
struct flight_cursor
{
    flight_epoch Epoch;
    celestial_body Moon;
    real64 Elapsed = 0;

    explicit flight_cursor(flight_epoch Start) : Epoch(Start), Moon{}
    {
        if(Epoch.LunarGravity) Moon = SystemAtTime(Epoch.Seconds).Bodies[MoonIndex];
    }

    bool Advance(const celestial_body &Body, spacecraft *Ship, real64 Dt, v2 Engine = {})
    {
        if(!Epoch.LunarGravity) return StepFlight(Body, Ship, Dt, Engine);
        Elapsed += Dt;
        celestial_body Next = SystemAtTime(Epoch.Seconds + Elapsed).Bodies[MoonIndex];
        v2 From = Ship->Position - Moon.Position;
        bool Flying = StepFlight(Body, Ship, Dt, Engine, {&Moon, &Next});
        // Sweep in the moving body's frame so a fast pass cannot skip contact.
        v2 Delta = Ship->Position - Next.Position - From;
        real64 D2 = Dot(Delta, Delta);
        real64 U = D2 > 0 ? fmin(1.0, fmax(0.0, -Dot(From, Delta) / D2)) : 0;
        v2 Closest = From + Delta * U;
        if(Dot(Closest, Closest) <= Moon.RadiusKm * Moon.RadiusKm)
        {
            real64 Entry = D2 > 0 ? fmax(0.0, U - sqrt(fmax(0.0,
                (Moon.RadiusKm * Moon.RadiusKm - Dot(Closest, Closest)) / D2))) : 0;
            Ship->Position = Next.Position + NormalizeOrZero(From + Delta * Entry) * Next.RadiusKm;
            Ship->Velocity = {};
            Flying = false;
        }
        Moon = Next;
        return Flying;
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
    v2 TargetPosition;

    real64 Duration() const { return Count ? Times[Count - 1] : 0; }
};

internal real64
PredictionHorizon(orbit_info Orbit)
{
    return Orbit.PeriodSeconds > 0 ? fmin(MaxPredictionSeconds, Orbit.PeriodSeconds) : MaxPredictionSeconds;
}

constexpr real64 CaptureRangeKm = 15000;

struct transfer_route
{
    int Origin, Destination;
    real64 AltitudeKm;
    real64 CaptureRange() const { return Destination == MoonIndex ? CaptureRangeKm : 30000; }
    real64 TargetRadius() const { return EpochSystem.Bodies[Destination].RadiusKm + AltitudeKm; }
};

internal transfer_route
Route(const game_state *State)
{
    return {State->Target == transfer_target::Earth ? MoonIndex : EarthIndex, State->Target == transfer_target::Earth ? EarthIndex : MoonIndex,
            State->ArrivalAltitudeKm ? (real64)State->ArrivalAltitudeKm : 500.0};
}

internal bool
TransferSelected(const game_state *State)
{
    return State->Target != transfer_target::None;
}

internal bool
NearLunarTarget(const game_state *State)
{
    return State->Target == transfer_target::Moon && !State->LegacyStaticMap &&
        Length(State->Ship.Position - SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex].Position) < CaptureRangeKm;
}

internal bool
MoonFrame(const game_state *State)
{
    if(State->LegacyStaticMap) return false;
    if(State->DisplayFrame == display_frame::Automatic) return NearLunarTarget(State);
    return State->DisplayFrame == display_frame::MoonCentered;
}

// Only the plotted coordinates follow the Moon. AtNode remains in world space.
internal void
PredictFlight(const celestial_body &Body, flight_prediction *Path, spacecraft Ship,
              real64 NodeSeconds = 0, flight_epoch Epoch = {}, const celestial_body *Anchor = nullptr,
              bool StopAtNode = false, int Destination = MoonIndex)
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
    Assert(!Anchor || Epoch.LunarGravity);
    const celestial_body &Reference = Anchor ? Cursor.Moon : Body;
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
    bool Distant = Anchor && (Length(R) >= CaptureRangeKm || Destination == EarthIndex);
    orbit_info IntegrationOrbit = Distant ? MeasureOrbit(Body, Ship) : Orbit;
    real64 Remaining = PredictionHorizon(IntegrationOrbit);
    if(Anchor && !Distant && !Orbit.Bound) Remaining = 86400;
    if(Destination == EarthIndex) Remaining = MaxPredictionSeconds;
    real64 Horizon = Remaining;
    while(Remaining > 0 && Path->Count < ArrayCount(Path->Points))
    {
        // Short steps near the primary, longer steps on the distant part of the orbit.
        const celestial_body &Primary = Distant ? Body : Reference;
        real64 Radius = Length(Ship.Position - Primary.Position);
        real64 Speed = fmax(Length(Ship.Velocity - Primary.Velocity), sqrt(Primary.Mu / Radius));
        real64 Dt = fmin(Remaining, 0.004 * Radius / Speed);
        if(Epoch.LunarGravity)
        {
            real64 Distance = fmax(Cursor.Moon.RadiusKm, Length(Ship.Position - Cursor.Moon.Position));
            real64 RelativeSpeed = fmax(Length(Ship.Velocity - Cursor.Moon.Velocity),
                                        sqrt(Cursor.Moon.Mu / Distance));
            Dt = fmin(Dt, 0.01 * Distance / RelativeSpeed);
        }
        bool Refine = Epoch.LunarGravity && IntegrationOrbit.Eccentricity > 0.8 && Radius < 60000;
        int Substeps = Refine ? (int)fmin(5.0, ceil(Dt / (200.0 / 120))) : 1;
        if(Destination == EarthIndex && Length(Ship.Position - Cursor.Moon.Position) < 40000)
            Substeps = (int)fmax(1.0, ceil(Dt / (200.0 / 120)));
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
            Flying = Cursor.Advance(Body, &Ship, Dt / Substeps);
        if(Epoch.LunarGravity)
        {
            const celestial_body &Target = Destination == MoonIndex ? Cursor.Moon : Body;
            real64 Range = Length(Ship.Position - Target.Position);
            if(Range < Path->TargetRange)
            {
                Path->TargetRange = Range;
                Path->TargetTime = EndTime;
                Path->TargetPosition = Target.Position;
                Path->TargetSpeed = Length(Ship.Velocity - Target.Velocity);
            }
        }
        R = Ship.Position - Reference.Position;
        Path->Points[Path->Count++] = Anchor ? Anchor->Position + R : Ship.Position;
        Remaining -= Dt;
        // Only label crossings reached by this prediction, in either direction.
        real64 NextSide = Dot(R, Normal);
        if(Epoch.LunarGravity && HasAxis && Flying)
        {
            // A moving perturber can rotate the apsides away from the initial axis.
            real64 Next = Dot(R, Ship.Velocity - Reference.Velocity);
            bool Pe = Radial <= 0 && Next > 0;
            bool Ap = Radial >= 0 && Next < 0;
            orbit_marker &Marker = Pe ? Path->Pe : Path->Ap;
            if((Pe || Ap) && !Marker.Visible)
            {
                real64 Partial = Dt * Radial / (Radial - Next);
                flight_cursor Sample({true, Epoch.Seconds + Elapsed});
                Sample.Advance(Body, &Previous, Partial);
                v2 Offset = Previous.Position - (Anchor ? Sample.Moon.Position : Body.Position);
                Marker = {true, Anchor ? Anchor->Position + Offset : Previous.Position, Length(Offset) - Reference.RadiusKm};
                (Pe ? Path->SecondsToPe : Path->SecondsToAp) = Elapsed + Partial;
            }
        }
        else if(!Epoch.LunarGravity && HasAxis && Side * NextSide <= 0)
        {
            // Interpolate the axis crossing inside the prediction step.
            real64 Fraction = Side != NextSide ? Side / (Side - NextSide) : 0.0;
            real64 Crossing = fmax(0.0, Horizon - Remaining - Dt * (1.0 - Fraction));
            if(Dot(R, Axis) > 0 && Orbit.PeriapsisKm > Body.RadiusKm && !Path->Pe.Visible)
            {
                Path->Pe = {true, Body.Position + Axis * Orbit.PeriapsisKm,
                            Orbit.PeriapsisKm - Body.RadiusKm};
                Path->SecondsToPe = Crossing;
            }
            if(Dot(R, Axis) < 0 && Orbit.ApoapsisKm > Body.RadiusKm && !Path->Ap.Visible)
            {
                Path->Ap = {true, Body.Position - Axis * Orbit.ApoapsisKm,
                            Orbit.ApoapsisKm - Body.RadiusKm};
                Path->SecondsToAp = Crossing;
            }
        }
        if(Destination == EarthIndex && Flying && Path->TargetRange < 30000 &&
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
    celestial_body Moon = SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex];
    PredictFlight(Body, &Path, State->Ship, 0, FlightEpoch(State), MoonFrame(State) ? &Moon : nullptr);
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
HohmannRadius(const game_state *State)
{
    return !TransferSelected(State) && State->ArrivalAltitudeKm ?
           Earth.RadiusKm + State->ArrivalAltitudeKm : TransferTargetRadiusKm;
}

internal void
UpdateNodeDeltaV(const celestial_body &Body, maneuver_node *Node, const flight_prediction &Path)
{
    if(Node->DeltaVMode == delta_v_mode::Manual || Node->IsTransfer() || Node->DeltaVMode == delta_v_mode::Arrival ||
       Node->DeltaVMode == delta_v_mode::Capture) return;
    Node->DeltaVMS = 0;
    Node->DeltaVMode = Path.ReachedNode ?
        SolveNodeDeltaV(Path.AtNode.Position - Body.Position, Path.AtNode.Velocity - Body.Velocity,
                        Node->TargetAltitudeKm ? Body.RadiusKm + Node->TargetAltitudeKm : TransferTargetRadiusKm, Body.Mu, &Node->DeltaVMS) :
        delta_v_mode::Unavailable;
    // Do not arm a burn displayed as 0.00 m/s.
    if(fabs(Node->DeltaVMS) < 0.005) Node->DeltaVMS = 0;
}

internal maneuver_node PlanTransfer(const game_state *State);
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
        if(Node->DeltaVMode == delta_v_mode::TargetRadius && Node->Pilot == pilot_mode::Complete &&
           Node->ArrivalSeconds + Node->Seconds > 0)
        {
            real64 Wait = Node->ArrivalSeconds + Node->Seconds;
            flight_prediction Arrival;
            PredictFlight(Body, &Arrival, State->Ship, Wait, FlightEpoch(State), nullptr, true);
            if(Arrival.ReachedNode)
            {
                orbit_info Orbit = MeasureOrbit(Body, Arrival.AtNode);
                *Node = {Wait, 1000 * (Orbit.CircularSpeed - Length(Arrival.AtNode.Velocity - Body.Velocity))};
                Node->DeltaVMode = delta_v_mode::Arrival;
                return;
            }
        }
        transfer_route Trip = Route(State);
        if((!Node->Visible() || Arrived) && TransferSelected(State) &&
           Length(State->Ship.Position - SystemAtTime(State->SimulationSeconds).Bodies[Trip.Destination].Position) < Trip.CaptureRange())
        {
            *Node = PlanCapture(State);
            return;
        }
        if(Node->Visible()) *Node = {};
        else if(TransferSelected(State))
        {
            *Node = PlanTransfer(State);
            return;
        }
        else
        {
            *Node = {600, Input.LegacyDeltaV ? 100.0 : 0.0};
            if(!Input.LegacyDeltaV) Node->DeltaVMode = delta_v_mode::TargetRadius;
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
            Node->MoonRelative = MoonFrame(State);
        }
    }
    if(Node->Seconds > 0 && (Input.MoveSeconds || Input.ChangeMS))
    {
        bool LunarNode = Node->MoonRelative;
        orbit_info Current = MeasureOrbit(LunarNode ? SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex] : Body, State->Ship);
        *Node = {fmin(PredictionHorizon(Current), fmax(1.0, Node->Seconds + Input.MoveSeconds)),
                 Node->DeltaVMS};
        Node->MoonRelative = LunarNode;
    }
    if(Node->Seconds > 0 && !Node->Held)
    {
        if(Node->MoonRelative) Mode = delta_v_mode::Manual;
        if(Mode != delta_v_mode::Manual)
        {
            flight_prediction Path;
            PredictFlight(Body, &Path, State->Ship, Node->Seconds, FlightEpoch(State));
            Node->TargetAltitudeKm = (uint16)(HohmannRadius(State) - Body.RadiusKm);
            Node->DeltaVMode = Mode;
            UpdateNodeDeltaV(Body, Node, Path);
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

internal maneuver_preview
PreviewNode(const celestial_body &Body, const flight_prediction &Path, const maneuver_node &Node,
            real64 FuelKg, flight_epoch Epoch)
{
    celestial_body Reference = Node.MoonRelative && Epoch.LunarGravity ?
        SystemAtTime(Epoch.Seconds + Node.Seconds).Bodies[MoonIndex] : Body;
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
        PredictFlight(Body, &Path, Ship, Node->Seconds, Epoch);
        UpdateNodeDeltaV(Body, Node, Path);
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

internal void
ArmManeuver(const celestial_body &Body, game_state *State)
{
    maneuver_node &Node = State->Node;
    if(!Node.Visible() || Node.Held) return;
    flight_prediction Path;
    celestial_body Moon = SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex];
    PredictFlight(Body, &Path, State->Ship, Node.Seconds, FlightEpoch(State), Node.MoonRelative ? &Moon : nullptr);
    UpdateNodeDeltaV(Body, &Node, Path);
    maneuver_preview Plan = PreviewNode(Body, Path, Node, FuelRemaining(State), FlightEpoch(State));
    if(Node.DeltaVMode == delta_v_mode::Capture)
    {
        Node = PlanCapture(State);
        if(Node.Held) return;
        Plan = Node.Original;
    }
    if(Node.IsTransfer())
    {
        Plan = Node.DeltaVMode == delta_v_mode::Correction ? Node.Original :
               TransferBurn(State, Path, Node.DeltaVMS, Node.Seconds);
        if(Plan.Valid && Plan.Feasible)
        {
            real64 Half = 0.5 * Plan.BurnSeconds;
            PredictFlight(Body, &Path, Plan.After, 0, FlightEpoch(State, Node.Seconds + Half),
                          nullptr, false, Route(State).Destination);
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
        real64 Radius = Node.DeltaVMS > 0 ? Plan.Orbit.ApoapsisKm : Plan.Orbit.PeriapsisKm;
        if(Radius > Body.RadiusKm)
        {
            v2 R = Plan.After.Position - Body.Position, V = Plan.After.Velocity - Body.Velocity;
            real64 Speed = fabs(R.X * V.Y - R.Y * V.X) / Radius;
            real64 SecondDV = 1000 * fabs(sqrt(Body.Mu / Radius) - Speed);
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

internal void
UpdateFlight(const celestial_body &Body, game_state *State, const game_input *Input,
             real64 DeltaTime, game_memory *Memory)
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
        // Keyboard: W/S for thrust, arrows for time/reset. Pad: D-pad and Y/A.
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
        // A short Up + Down chord can start and finish between two updates.
        bool Circular = Keyboard ? (Reset && (Controller.MoveUp.EndedDown || WasPressed(Controller.MoveUp)))
                                 : WasPressed(Controller.ActionLeft);
        if(Reset || Circular)
        {
            *Ship = MakeInitialShip(Body, Circular);
            State->FuelUsedKg = 0;
            State->SimulationSeconds = 0;
            State->Node = {};
            State->WaitForWarpRelease = false;
            State->Crashed = false;
            State->Target = transfer_target::None;
            State->ArrivalAltitudeKm = 0;
            State->DisplayFrame = display_frame::Automatic;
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

    const maneuver_input &Controls = Input->Maneuver;
    maneuver_node &Node = State->Node;
    if(State->Crashed) return;
    if(!Controls.PlaybackVersion && Controls.ToggleFrame)
        State->DisplayFrame = MoonFrame(State) ? display_frame::EarthCentered : display_frame::MoonCentered;
    if(!Controls.PlaybackVersion && Controls.ToggleTarget)
    {
        bool Selected = TransferSelected(State);
        bool NearMoon = Length(Ship->Position - SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex].Position) < CaptureRangeKm;
        if(NearMoon)
            State->Target = State->Target == transfer_target::Earth ? transfer_target::Moon : transfer_target::Earth;
        else
            State->Target = State->Target == transfer_target::Moon ? transfer_target::None : transfer_target::Moon;
        if(Selected != TransferSelected(State)) State->ArrivalAltitudeKm = 0;
        Node = {};
        State->WaitForWarpRelease = true;
    }
    if(!TransferSelected(State) && Controls.AltitudeStepKm && !Controls.PlaybackVersion &&
       !Node.Automatic() && !Node.Cruising && (!Node.Visible() || Node.IsHohmann() || Node.DeltaVMode == delta_v_mode::Unavailable))
    {
        real64 Alt = HohmannRadius(State) - Earth.RadiusKm;
        real64 Step = Controls.AltitudeStepKm;
        real64 Next = Step > 0 ? floor(Alt / Step + 1) * Step : ceil(Alt / -Step - 1) * -Step;
        State->ArrivalAltitudeKm = (uint16)fmin(40000, fmax(100, Next));
        Node = {};
    }
    if(TransferSelected(State) && Controls.AltitudeStepKm && !Controls.PlaybackVersion &&
       !Node.Automatic() && !Node.Cruising && (!Node.Visible() ||
       (Node.DeltaVMode == delta_v_mode::Transfer && (!Node.Held || Node.Pilot == pilot_mode::Blocked))))
    {
        State->ArrivalAltitudeKm = (uint16)fmin(2000, fmax(100, Route(State).AltitudeKm + Controls.AltitudeStepKm));
        Node = {};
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
    if(Node.Cruising && Node.IsTransfer() && !Node.CheckedMidcourse &&
       Node.Seconds + Node.ArrivalSeconds <= 0.5 * Node.ArrivalSeconds)
        CheckMidcourse(State);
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
    if(!State->LegacyStaticMap) State->SimulationSeconds += Elapsed;
    AdvanceManeuver(Body, &Node, *Ship, FuelKg, Elapsed, Burn.Seconds, Start);
    // Group at most 200 fixed ticks per step, matching the old 200x precision.
    constexpr int MaxScalePerStep = 200;
    int Steps = (Scale + MaxScalePerStep - 1) / MaxScalePerStep;
    real64 StepSeconds = DeltaTime * ((real64)Scale / Steps);
    flight_cursor Cursor(Start);
    bool LocalTrail = MoonFrame(State);
    for(int I = 0; I < Steps; ++I)
    {
        SampleTrail(Trail, LocalTrail ? Ship->Position - Cursor.Moon.Position : Ship->Position);
        bool Flying = Command.Delay <= 0 || Cursor.Advance(Body, Ship, Command.Delay);
        if(Flying && Burn.Seconds > 0)
        {
            // Burns always run at 1x. On depletion, coast for the rest of the tick.
            Assert(Steps == 1);
            v2 Engine = ShipForward(Ship->Rotation) * Burn.AccelKmS2;
            Flying = Cursor.Advance(Body, Ship, Burn.Seconds, Engine);
            State->FuelUsedKg = Burn.FuelKg >= FuelKg ? FuelCapacityKg :
                                State->FuelUsedKg + Burn.FuelKg;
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
            if(Start.LunarGravity) State->SimulationSeconds = Start.Seconds + Cursor.Elapsed;
            State->Crashed = true;
            Node = {};
            return;
        }
    }
    if(Node.Pilot == pilot_mode::Burning)
    {
        if(Node.FiredSeconds >= Node.Original.BurnSeconds - 1.e-9)
        {
            FinishManeuver(Node.MoonRelative ?
                           SystemAtTime(State->SimulationSeconds).Bodies[MoonIndex] : Body, State);
            Node.Cruising = Node.IsTransfer();
            if(Node.Cruising)
            {
                flight_prediction Coast;
                PredictFlight(Body, &Coast, *Ship, 0, FlightEpoch(State), nullptr, false, Route(State).Destination);
                Node.ArrivalSeconds = (real32)(Coast.TargetTime - Node.Seconds);
                if(!ArrivalFeasible(Coast, Route(State), FuelRemaining(State)))
                    Node.Cruising = false;
            }
            else if(Node.DeltaVMode == delta_v_mode::TargetRadius && !TransferSelected(State))
            {
                flight_prediction Coast;
                PredictFlight(Body, &Coast, *Ship, 0, FlightEpoch(State));
                bool Raise = Node.DeltaVMS > 0;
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
    Input.Toggle = true;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.Seconds == 600 && Node.DeltaVMode != delta_v_mode::Manual && !Node.Automatic());
    if constexpr(FlightIntegrator == integrator::VelocityVerlet && TransferTargetRadiusKm == 10000)
        Assert(fabs(Node.DeltaVMS - 638.79) < 0.01);
    AdvanceManeuver(Earth, &Node, State.Ship, 4000, 600, 0);
    Assert(Node.Seconds == 0 && Node.Visible() && Node.Original.Valid);
    AdvanceManeuver(Earth, &Node, State.Ship, 4000, 30, 0);
    Assert(Node.Seconds == -30 && Node.FiredSeconds == 0 && Node.Visible());
    EditManeuver(Earth, &Node, &State, Input);
    Assert(!Node.Visible());

    EditManeuver(Earth, &Node, &State, Input);
    Input = {};
    Input.MoveSeconds = 60;
    EditManeuver(Earth, &Node, &State, Input);
    Assert(Node.Seconds == 660 && Node.DeltaVMode != delta_v_mode::Manual);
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
        State.Camera.ViewHeightKm = 144000;
        camera_2d View = MakeCamera(Earth.Position, Input.Width, Input.Height, State.Camera.ViewHeightKm);
        Input.Click = WorldToScreen(View, Path.Ap.Position) + v2{4, 3};
        Assert(PickManeuverTime(Earth, &State, Input) == Path.SecondsToAp);
        if constexpr(TransferTargetRadiusKm == 10000)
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
    Assert(FlightTimeScale(&Input) == 1000);
    Input.WarpKeys = 2;
    Assert(FlightTimeScale(&Input) == 5000);
    Input.WarpKeys = 4;
    Assert(FlightTimeScale(&Input) == 10000);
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
TestLunarOrbit()
{
    auto MoonAt = [](real64 T) { return SystemAtTime(T).Bodies[MoonIndex]; };
    real64 Period = LunarOrbit.PeriodSeconds;
    celestial_body Start = MoonAt(0);
    Assert(Length(Start.Position - MoonAtEpoch.Position) < 1.e-7 && Start.Velocity.Y > 0);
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
    auto ExpectedGravity = [](const celestial_body &Source, v2 P)
    {
        return GravityAt(Earth, P) + GravityAt(Source, P) - GravityAt(Source, Earth.Position);
    };
    constexpr real64 Dt = 1.0 / 120;
    constexpr real64 Step = 200 * Dt;
    Input.Controllers[0].IsConnected = true;
    Input.Controllers[0].MoveUp.EndedDown = true;
    v2 Initial = State.Ship.Velocity;
    v2 First = ExpectedGravity(Moon, State.Ship.Position);
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.Ship.Velocity.X < Initial.X - 0.001);
    if constexpr(FlightIntegrator == integrator::VelocityVerlet)
    {
        celestial_body Next = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
        v2 Last = ExpectedGravity(Next, State.Ship.Position);
        Assert(Length(State.Ship.Velocity - (Initial + (First + Last) * (0.5 * Step))) < 1.e-12);
    }
}

internal void
TestMoonFrame()
{
    game_state State = {};
    State.Target = transfer_target::Moon;
    State.SimulationSeconds = 123456;
    celestial_body Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    real64 R = Moon.RadiusKm + 500;
    State.Ship = {Moon.Position + v2{R, 0}, Moon.Velocity + v2{0, sqrt(Moon.Mu / R)}};
    Assert(MoonFrame(&State));
    flight_prediction Path;
    real64 Period = MeasureOrbit(Moon, State.Ship).PeriodSeconds;
    PredictFlight(Earth, &Path, State.Ship, Period / 4, FlightEpoch(&State), &Moon);
    Assert(Path.ReachedNode && !Path.Impact && fabs(Path.Duration() - Period) < 0.001);
    Assert(Length(Path.Points[Path.Count - 1] - State.Ship.Position) < 5);
    celestial_body Future = SystemAtTime(State.SimulationSeconds + Period / 4).Bodies[MoonIndex];
    Assert(Length(Path.AtNode.Position - Future.Position - v2{0, R}) < 2);
    maneuver_node Node = {Period / 4, 10};
    Node.MoonRelative = true;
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
    Assert(State.Node.MoonRelative && fabs(State.Node.Seconds - Period / 4) < 2);
    game_memory Memory = {};
    game_input Switch = {};
    Switch.Maneuver.ToggleFrame = true;
    game_state Control = State;
    game_input Idle = {};
    UpdateFlight(Earth, &Control, &Idle, 1.0 / 120, &Memory);
    UpdateFlight(Earth, &State, &Switch, 1.0 / 120, &Memory);
    Assert(!MoonFrame(&State) && NearLunarTarget(&State));
    Assert(State.Node.MoonRelative && State.Node.Seconds == Control.Node.Seconds);
    Assert(Length(State.Ship.Position - Control.Ship.Position) == 0 &&
           Length(State.Ship.Velocity - Control.Ship.Velocity) == 0);
    ArmManeuver(Earth, &State);
    Assert(State.Node.Automatic() && State.Node.Original.Direction.X < -0.999);
    UpdateFlight(Earth, &State, &Switch, 1.0 / 120, &Memory);
    Assert(MoonFrame(&State) && State.Node.Automatic());
    State.DisplayFrame = display_frame::Automatic;
    Moon = SystemAtTime(State.SimulationSeconds).Bodies[MoonIndex];
    State.Ship.Position = Moon.Position + v2{R, 0};
    State.Ship.Velocity = Moon.Velocity + v2{0, sqrt(1.1 * Moon.Mu / R)};
    PredictFlight(Earth, &Path, State.Ship, 0, FlightEpoch(&State), &Moon);
    Assert(Path.Ap.Visible && fabs(Length(Path.Ap.Position - Moon.Position) - R * 1.1 / 0.9) < 3);
    State.Target = transfer_target::None;
    Assert(!MoonFrame(&State));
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
    Assert(HohmannRadius(&State) == Earth.RadiusKm + 3600);
    State.ArrivalAltitudeKm = 300;
    Input = {};
    Input.Maneuver.Toggle = true;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    Assert(State.Node.DeltaVMS < 0 && State.Node.TargetAltitudeKm == 300);
    State.Node = {};
    State.ArrivalAltitudeKm = 0;
    Input = {};
    State.Target = transfer_target::Moon;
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
    Input.Maneuver.ToggleTarget = true;
    UpdateFlight(Earth, &State, &Input, 1.0 / 120, &Memory);
    transfer_route Trip = Route(&State);
    Assert(Trip.Origin == MoonIndex && Trip.Destination == EarthIndex && !DepartureIssue(&State, Trip));
    flight_prediction Path = {};
    Path.Count = 1;
    Path.Times[0] = 1200;
    Path.TargetTime = 600;
    Path.TargetRange = Trip.TargetRadius();
    Path.TargetSpeed = 11;
    Assert(ArrivalFeasible(Path, Trip, FuelCapacityKg) && !ArrivalFeasible(Path, Trip, 0));
}

internal void
TestLunarFlightControls()
{
    game_state State = {};
    game_memory Memory = {};
    game_input Input = {};
    constexpr real64 Dt = 1.0 / 120;
    State.Ship = MakeInitialShip(Earth);
    Input.Maneuver.ToggleTarget = true;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
    Assert(State.Target == transfer_target::Moon && !State.Node.Visible());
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
    Input = {};
    Input.WarpKeys = 4;
    UpdateFlight(Earth, &State, &Input, Dt, &Memory);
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
    Assert(Length(Path.AtNode.Position - Earth.Position) > LunarSemiMajorKm);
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
    auto Tick = [&]() { UpdateCamera(EpochSystem, &View, &Input, Ship, 1.0 / 120); };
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

    Keys.LeftShoulder = Keys.RightShoulder = {1, true};
    Tick();
    Keys.LeftShoulder = Keys.RightShoulder = {};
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
};

internal transfer_encounter
Encounter(const flight_prediction &Path, real64 Offset, int Destination)
{
    if(Path.TargetTime <= 0 || Path.TargetTime >= Path.Duration() || Path.TargetRange > 100000) return {};
    return {Offset + Path.TargetTime, Path.TargetRange - EpochSystem.Bodies[Destination].RadiusKm, Path.TargetPosition};
}

internal real64
DrawManeuverPath(const celestial_body &Body, game_offscreen_buffer *Buffer,
                 camera_2d Camera, maneuver_preview *Plan, flight_epoch Epoch,
                 transfer_encounter *Approach, real64 Offset, const celestial_body *Anchor, bool Transfer, int Destination)
{
    // A confirmed or proposed transfer has a fixed cutoff state and absolute epoch.
    // Cache map coordinates, never pixels, so zoom and pan remain responsive.
    struct transfer_cache
    {
        flight_prediction Path;
        spacecraft After;
        real64 EpochSeconds;
        bool LunarView, Valid;
        int Destination;
        v2 Origin;
    };
    local_persist transfer_cache Cache = {};
    flight_prediction Scratch;
    flight_prediction &Future = Transfer ? Cache.Path : Scratch;
    bool Hit = Transfer && Cache.Valid && Cache.Destination == Destination && Cache.LunarView == (Anchor != nullptr) &&
               fabs(Cache.EpochSeconds - Epoch.Seconds) < 1.e-5 &&
               Cache.After.Position.X == Plan->After.Position.X && Cache.After.Position.Y == Plan->After.Position.Y &&
               Cache.After.Velocity.X == Plan->After.Velocity.X && Cache.After.Velocity.Y == Plan->After.Velocity.Y;
    if(!Hit)
    {
        PredictFlight(Body, &Future, Plan->After, 0, Epoch, Anchor, false, Destination);
        if(Transfer)
        {
            Cache.After = Plan->After;
            Cache.EpochSeconds = Epoch.Seconds;
            Cache.LunarView = Anchor != nullptr;
            Cache.Origin = Anchor ? Anchor->Position : v2{};
            Cache.Destination = Destination;
            Cache.Valid = true;
        }
    }
    v2 Shift = Transfer && Anchor ? Anchor->Position - Cache.Origin : v2{};
    *Approach = Encounter(Future, Offset, Destination);
    v2 Start = Plan->After.Position;
    if(Anchor) Start = Anchor->Position + (Start - SystemAtTime(Epoch.Seconds).Bodies[MoonIndex].Position);
    v2 Previous = WorldToScreen(Camera, Start);
    for(int I = 0; I < Future.Count; ++I)
    {
        v2 Point = WorldToScreen(Camera, Future.Points[I] + Shift);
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
    // Skip a distant orbit in the local flight view, including every frame near Earth.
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
    for(const celestial_body &Body : System.Bodies)
        DrawCelestialBody(Buffer, Camera, Body);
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
    Input.WheelSteps = -64;
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 120);
    Assert(View.ViewHeightKm == MaxViewHeightKm);
    camera_2d Wide = MakeCamera(View.WorldCenter, 1920, 1080, View.ViewHeightKm);
    v2 MoonPixel = WorldToScreen(Wide, MoonAtEpoch.Position);
    Assert(MoonPixel.X > Wide.ScreenCenter.X && MoonPixel.X < 1920);
#if HANDMADE_INTERNAL
    Assert(MoonPixel.X + 36 < 1920 - DebugPanelInset);
#endif
    Assert(Length(ScreenToWorld(Wide, MoonPixel) - MoonAtEpoch.Position) < 1.e-8);

    Input.WheelSteps = 0;
    Keys.LeftShoulder = Keys.RightShoulder = {2, false};
    UpdateCamera(EpochSystem, &View, &Input, {}, 1.0 / 120);
    Assert(View.Mode == CameraFree && View.ViewHeightKm < MaxViewHeightKm);
    uint32 Pixels[180][320] = {};
    game_offscreen_buffer Buffer = {Pixels, 320, 180, (int)sizeof(Pixels[0])};
    camera_2d Map = MakeCamera(View.WorldCenter, Buffer.Width, Buffer.Height, View.ViewHeightKm);
    for(int I = 0; I < 32; ++I)
        Assert(InCameraView(Map, SystemAtTime(LunarOrbit.PeriodSeconds * I / 32).Bodies[MoonIndex].Position));
    celestial_system System = SystemAtTime(0);
    DrawCelestialBodies(&Buffer, Map, System);
    for(const celestial_body &Body : System.Bodies)
    {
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

internal void
RenderFlightScene(game_offscreen_buffer *Buffer, const game_memory *Memory)
{
    const game_state *State = (const game_state *)Memory->PermanentStorage;
    celestial_system System = State->LegacyStaticMap ? EpochSystem : SystemAtTime(State->SimulationSeconds);
    const celestial_body &Body = System.Bodies[EarthIndex];
    const spacecraft *Ship = &State->Ship;
    const camera_state *View = &State->Camera;
    camera_2d Camera = MakeCamera(View->WorldCenter, Buffer->Width, Buffer->Height, View->ViewHeightKm);

    const celestial_body &Moon = System.Bodies[MoonIndex];
    const celestial_body *Anchor = MoonFrame(State) ? &Moon : nullptr;
    const celestial_body &Reference = Anchor ? Moon : Body;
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
    if(!State->LegacyStaticMap && !Anchor) DrawBodyOrbit(Buffer, Camera, Body.Position, LunarOrbit);
#if HANDMADE_INTERNAL
    if(Buffer->DebugShowHUD) DebugDrawBodySeparation(Buffer, Camera, Body, Moon);
    const debug_conservation *Stats = DebugConservationStorage(Memory);
    bool ShowDiagnostics = Buffer->DebugShowHUD && Stats && DebugMatchesShip(*Stats, *Ship);
    real64 StartKm = Length(Ship->Position - Body.Position);
    real64 TargetKm = HohmannRadius(State);
    // The reference orbit and plan are available even before the first physics tick.
    bool ShowTransfer = Buffer->DebugShowHUD;
    PanelBottom = ShowTransfer ? DebugTransferBottom : DebugInstrumentsBottom;
    maneuver_node Node = Buffer->DebugShowHUD ? State->Node : maneuver_node{};
    if(!Node.Held) NodeSeconds = Node.Seconds;
    if(Node.Visible()) PanelBottom = DebugNodeBottom;
    else if(Buffer->Height >= DebugNodeTop + 36) PanelBottom = DebugNodeTop + 36;
    if(ShowTransfer && !TransferSelected(State))
        DrawCircle(Buffer, WorldToScreen(Camera, Body.Position), TargetKm * Camera.PixelsPerKm, 0xFFD36A);
#endif
    v2 Launch = WorldToScreen(Camera, MakeInitialShip(Body).Position);
    if(!Anchor) DrawCircle(Buffer, BodyCenter, Length(Launch - BodyCenter), 0x365271);
    // Draw the history backward from the ship to the oldest sample.
    const flight_trail &Trail = State->Trail;
    constexpr int Capacity = ArrayCount(Trail.Points);
    v2 Previous = Center;
    for(int I = 0; I < Trail.Count; ++I)
    {
        int Index = (Trail.Next + Capacity - 1 - I) % Capacity;
        v2 Point = WorldToScreen(Camera, Anchor ? Moon.Position + Trail.Points[Index] : Trail.Points[Index]);
        DrawLine(Buffer, Previous, Point, 0xE3A550);
        Previous = Point;
    }
    // Draw over the trail so both paths remain visible on a circular orbit.
    flight_prediction Path;
    if(State->Crashed)
    {
        DrawCelestialBodies(Buffer, Camera, System);
        DrawCircle(Buffer, Center, 12, 0xFF664B);
        DrawBitmapText(Buffer, Buffer->Width / 2 - 207, 70, "COLLISION   DOWN TO RESET", 3, 0xFF664B);
        return;
    }
    transfer_route Trip = Route(State);
    bool Returning = State->Target == transfer_target::Earth && State->Node.IsTransfer() &&
                     State->Node.Pilot == pilot_mode::Complete;
    PredictFlight(Body, &Path, *Ship, NodeSeconds, FlightEpoch(State), Anchor, false, Returning ? EarthIndex : MoonIndex);
#if HANDMADE_INTERNAL
    if(!Node.Held) UpdateNodeDeltaV(Body, &Node, Path);
    bool Capture = Node.DeltaVMode == delta_v_mode::Capture;
    bool Transfer = Node.IsTransfer();
    maneuver_preview Preview = Node.Held || Capture || Transfer ? Node.Original :
                               PreviewNode(Body, Path, Node, FuelRemaining(State), FlightEpoch(State));
    real64 PlannedSeconds = 0;
    transfer_encounter Approach = State->Target == transfer_target::Earth && !Returning ? transfer_encounter{} : Encounter(Path, 0, Trip.Destination);
    real64 Offset = Node.Seconds + (Transfer ? Preview.BurnSeconds * 0.5 : 0);
    bool ShowNode = Preview.Valid && Node.Pilot != pilot_mode::Complete && Node.Pilot != pilot_mode::Cancelled;
    if(ShowNode && Node.DeltaVMS != 0)
    {
        transfer_encounter Planned = {};
        PlannedSeconds = DrawManeuverPath(Body, Buffer, Camera, &Preview, FlightEpoch(State, Offset), &Planned, Offset, Anchor, Transfer, Transfer ? Trip.Destination : MoonIndex);
        if(Anchor) Preview.After.Position = Moon.Position + (Preview.After.Position -
            SystemAtTime(State->SimulationSeconds + Offset).Bodies[MoonIndex].Position);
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
            DebugDrawGravity(Buffer, Body, Moon, Ship->Position, Path.Duration(), PlannedSeconds);
                if(!Anchor && InCameraView(Camera, Moon.Position))
                DebugDrawLunarOrbit(Buffer, Moon, Body, LunarOrbit, State->SimulationSeconds);
        }
        DebugDrawOrbitHUD(Buffer, *Ship, Reference, Anchor ? "Y MOON FRAME" : "Y EARTH FRAME");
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
            if(TransferSelected(State))
            {
                constexpr uint32 Gold = 0xFFD36A;
                const celestial_body &Target = System.Bodies[Trip.Destination];
                real64 Range = Length(Ship->Position - Target.Position);
                bool Near = Range < Trip.CaptureRange();
                DebugInstrumentPanel(Buffer, PanelX, 516, DebugTransferBottom, State->Target == transfer_target::Earth ? "TARGET EARTH" : "TARGET MOON", Gold);
                int X = PanelX + 12;
                char Text[160];
                if(Near)
                {
                    orbit_info Local = MeasureOrbit(Target, *Ship);
                    sprintf_s(Text, "ALTITUDE %10.1f KM\nSPEED    %10.1f M/S", Range - Target.RadiusKm,
                              Length(Ship->Velocity - Target.Velocity) * 1000);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                    if(Local.Bound)
                        sprintf_s(Text, "     PE %10.1f KM\n     AP %10.1f KM",
                                  Local.PeriapsisKm - Target.RadiusKm, Local.ApoapsisKm - Target.RadiusKm);
                    else sprintf_s(Text, "UNBOUND\nFLYBY WITHOUT BRAKING");
                    DrawBitmapText(Buffer, X, 603, Text, 2, Gold);
                }
                else
                {
                    sprintf_s(Text, "TARGET ALT %8.0f KM\nRANGE      %8.0f KM", Trip.AltitudeKm, Range);
                    DrawBitmapText(Buffer, X, 560, Text, 2, 0xEDF6FF);
                }
                if(!Near && Approach.Seconds > 0)
                {
                    int T = (int)Approach.Seconds;
                    sprintf_s(Text, "FLYBY ALT %9.1f KM\nETA   %2dD %02d:%02d:%02d", Approach.Height,
                              T / 86400, T / 3600 % 24, T / 60 % 60, T % 60);
                    DrawBitmapText(Buffer, X, 603, Text, 2, Gold);
                    v2 P = WorldToScreen(Camera, Anchor ? Moon.Position + Approach.Position - SystemAtTime(State->SimulationSeconds + Approach.Seconds).Bodies[MoonIndex].Position : Approach.Position);
                    if(P.X > 350 && P.X < PanelX - 16 && P.Y > 32 && P.Y < Buffer->Height - 16)
                    {
                        DrawCircle(Buffer, P, 13, Gold);
                        DrawBitmapText(Buffer, (int)P.X - 42, (int)P.Y - 32, "ARRIVAL", 2, Gold);
                    }
                }
                else if(!Near)
                {
                    const char *Issue = DepartureIssue(State, Trip);
                    DrawBitmapText(Buffer, X, 603, Issue ? Issue : "PARKING ORBIT READY", 2, Issue ? 0xFFA565 : 0x85ABC7);
                }
                const char *Hint = Node.Cruising ? "AUTO COAST  ENTER STOP" :
                    Node.DeltaVMode == delta_v_mode::Correction && !Node.Held ? "ENTER CORRECT   M SKIP" :
                    Capture && Node.Automatic() ? "BRAKING PLAN  ENTER STOP" :
                    Node.Automatic() ? "TRANSFER  ENTER CANCEL" :
                    Node.Pilot == pilot_mode::Blocked ? "CHECK ORBIT / FUEL" :
                    Near && !Node.Visible() && MeasureOrbit(Target, *Ship).Bound && MeasureOrbit(Target, *Ship).Eccentricity < 0.02 ? "RMB PLAN MANEUVER" :
                    Near && (!Node.Visible() || (Transfer && Node.Pilot == pilot_mode::Complete)) ? "M PLAN CAPTURE" :
                    Node.Held ? "M CLEAR" :
                    Node.Visible() ? "ENTER CONFIRM   M CLEAR" : "M PLAN FROM PARKING ORBIT";
                DrawBitmapText(Buffer, X, 652, Hint, 2, 0x4EDCA0);
                DrawBitmapText(Buffer, X, 676, Near ? "T TARGET   Q+E OVERVIEW" : "[ ] ALT KM  SHIFT FINE", 2, 0x85ABC7);
            }
            else if(ShowTransfer)
            {
                hohmann_transfer Plan = PlanHohmann(StartKm, TargetKm, Body.Mu,
                                                    DryMassKg, FuelKg, ExhaustVelocityMS, MaxThrustN);
                DebugDrawTransfer(Buffer, PanelX, Plan, StartKm - Body.RadiusKm, TargetKm - Body.RadiusKm, Node);
            }
            DebugDrawManeuver(Buffer, PanelX, Node, Preview, TargetKm - Earth.RadiusKm);
        }
    }
#endif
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
        TestAutopilot();
#if HANDMADE_INTERNAL
        TestManeuver();
#endif
        TestEngineThrust();
        TestFuelConsumption();
        TestRemainingDeltaV();
        TestThrustControls();
        TestConservation();
        TestTimeWarp();
        TestLunarOrbit();
        TestLunarGravity();
        TestLunarPrediction();
        TestLunarFlightControls();
        TestTransferControls();
        TestMoonFrame();
        TestTransferPrediction();
        TestFlightPrediction();
        TestOrbitIntegrators();
        TestCamera();
        TestCameraControls();
        TestCameraTargetCycle();
        TestSystemView();
        TestDrawing();
        TestShipRotation();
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
        ResetCamera(PrimaryBody, &GameState->Camera);
        GameState->Node = {};
        GameState->WaitForWarpRelease = false;
        GameState->SimulationSeconds = 0;
        GameState->LegacyStaticMap = false;
        GameState->Target = transfer_target::None;
        GameState->ArrivalAltitudeKm = 0;
        GameState->DisplayFrame = display_frame::Automatic;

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
    bool WasLocal = MoonFrame(GameState);
    real64 PreviousTime = GameState->SimulationSeconds;
    bool WasCruising = GameState->Node.Cruising;
    UpdateFlight(PrimaryBody, GameState, Input, DeltaTime, Memory);
    celestial_system System = GameState->LegacyStaticMap ? EpochSystem : SystemAtTime(GameState->SimulationSeconds);
    bool Local = MoonFrame(GameState);
    camera_state &Camera = GameState->Camera;
    if(Local && WasLocal && Camera.Mode == CameraFree && Camera.BodyIndex == MoonIndex)
        Camera.WorldCenter = Camera.WorldCenter + (System.Bodies[MoonIndex].Position -
                             SystemAtTime(PreviousTime).Bodies[MoonIndex].Position);
    UpdateCamera(System, &Camera, Input, GameState->Ship.Position, DeltaTime);
    if(Local && Camera.Mode == CameraFree &&
       Length(Camera.WorldCenter - System.Bodies[MoonIndex].Position) < CaptureRangeKm)
        Camera.BodyIndex = MoonIndex;
    if(Local != WasLocal)
    {
        GameState->Trail.Next = GameState->Trail.Count = 0;
        // Manual switches preserve focus and zoom for direct comparison.
        if(!Version && Input->Maneuver.ToggleFrame) return;
        if(Local)
        {
            Camera.Mode = CameraBody;
            Camera.BodyIndex = MoonIndex;
            Camera.WorldCenter = System.Bodies[MoonIndex].Position;
            Camera.ViewHeightKm = fmax(9000.0, 2.4 * Length(GameState->Ship.Position - Camera.WorldCenter));
        }
        else FrameCelestialBodies(System, &GameState->Camera, true, false);
    }
    else if(WasCruising && !GameState->Node.Cruising && GameState->Target == transfer_target::Earth &&
            GameState->DisplayFrame == display_frame::Automatic &&
            Length(GameState->Ship.Position - Earth.Position) < Route(GameState).CaptureRange())
        ResetCamera(Earth, &Camera);
    else if(Local && WasCruising && !GameState->Node.Cruising &&
            Camera.Mode == CameraBody && Camera.BodyIndex == MoonIndex &&
            Length(GameState->Ship.Position - Camera.WorldCenter) < 3750)
        Camera.ViewHeightKm = 9000;
    else if(!Version && Input->Maneuver.ToggleTarget && TransferSelected(GameState))
        FrameCelestialBodies(System, &GameState->Camera, true, false);
}

extern "C" __declspec(dllexport)
GAME_RENDER(GameRender)
{
    RenderFlightScene(Buffer, Memory);
}
