#pragma once

// A zero-revolution prograde Lambert arc supplies an escape direction and
// speed. Only the full gravity simulation below can validate a departure.
struct planet_seed
{
    real64 Cost, Duration;
    v2 Excess;
};

internal planet_seed
PlanetSeed(const celestial_body &From, const celestial_body &To, real64 Seconds)
{
    v2 R = From.Position, S = To.Position;
    real64 Mu = EpochSystem.Bodies[SunIndex].Mu;
    real64 A = Length(R), B = Length(S);
    real64 K = copysign(sqrt(fmax(0, A * B + Dot(R, S))), R.X * S.Y - R.Y * S.X);
    if(fabs(K) < 1) return {};
    // Universal variables for elliptic transfers. Bisect sqrt(z) in (0, 2pi).
    real64 Low = 0, High = 2 * Pi64, Y = 0;
    for(int I = 0; I < 48; ++I)
    {
        real64 X = (Low + High) * 0.5;
        real64 D = sqrt(2.0) * sin(X * 0.5);
        Y = A + B - K * sqrt(2.0) * cos(X * 0.5);
        real64 T = (Y * (X - sin(X)) / (D * D * D) + K) * sqrt(Y / Mu);
        if(T < Seconds) Low = X;
        else High = X;
    }
    if(Low < 1.e-4 || Y <= 0) return {};
    real64 G = K * sqrt(Y / Mu);
    v2 Departure = (S - R * (1 - Y / A)) * (1 / G) - From.Velocity;
    v2 Arrival = (S * (1 - Y / B) - R) * (1 / G) - To.Velocity;
    return {Length(Departure) + Length(Arrival), Seconds, Departure};
}

constexpr real64 PlanetDay = 86400.0;
constexpr real64 PlanetTick = (real32)(1.0 / 120.0);
constexpr real64 PlanetWarpStep = KeyboardWarp[2] * PlanetTick;

// Partition one warp tick identically in flight and in the final prediction.
// At planetary distances a single long step is enough. Resolve close passes
// using the velocity relative to the approaching body, including the Earth.
internal int
PlanetSubsteps(const celestial_system &System, const spacecraft &Ship, real64 Seconds)
{
    real64 Limit = Seconds;
    for(const celestial_body &Body : System.Bodies)
    {
        real64 Range = Length(Ship.Position - Body.Position);
        if(Range < 2000000)
            Limit = fmin(Limit, 0.001 * Range / fmax(1, Length(Ship.Velocity - Body.Velocity)));
    }
    return (int)fmax(1, ceil(Seconds / fmax(200 * PlanetTick, Limit)));
}

internal real64
PlanetMiss(const flight_prediction &Path, transfer_route Trip)
{
    real64 Goal = Trip.TargetRadius();
    real64 Mu = EpochSystem.Bodies[Trip.Destination].Mu;
    v2 P = Path.TargetOffset, W = Path.TargetRelativeVelocity;
    real64 Speed = sqrt(fmax(1.e-8, Dot(W, W) + 2 * Mu * (1 / Goal - 1 / Path.TargetRange)));
    return (P.X * W.Y - P.Y * W.X) / Speed - Goal;
}

// Sample the plotted arc independently of the integration steps. In particular,
// a distant encounter must not depend on the ordinary seven-day map horizon.
internal void
PlanetPass(spacecraft Ship, flight_epoch Start, int Destination, real64 Duration,
           flight_prediction *Path, int Frame, transfer_progress *Progress = nullptr, bool Coarse = false)
{
    Path->Count = 0;
    Path->Impact = false;
    Path->TargetTime = 0;
    Path->TargetRange = 1.e30;
    flight_cursor Cursor(Start);
    const celestial_body &Target = Cursor.System.Bodies[Destination];
    v2 Origin = Cursor.System.Bodies[Frame].Position;
    real64 NextPoint = 0;
    real64 Horizon = Duration * 1.2 + PlanetDay;
    int Left = 0;
    real64 Dt = 0;
    for(int I = 0; I < 160000 && Cursor.Elapsed < Horizon; ++I)
    {
        if(Progress && Progress->Cancel.load()) return;
        v2 R = Ship.Position - Target.Position, V = Ship.Velocity - Target.Velocity;
        real64 Radius = Length(R);
        if((Cursor.Elapsed > 0.65 * Duration || Radius < 1000000) && Radius < Path->TargetRange)
        {
            Path->TargetTime = Cursor.Elapsed;
            Path->TargetRange = Radius;
            Path->TargetPosition = Target.Position;
            Path->TargetRelativeVelocity = V;
            Path->TargetOffset = R;
            Path->TargetSpeed = Length(V);
        }
        bool Passed = Path->TargetTime > 0 && Cursor.Elapsed > Path->TargetTime + 1200 &&
                      (Path->TargetRange < 1000000 || Cursor.Elapsed > Duration * 1.1);
        if((Cursor.Elapsed >= NextPoint || Passed) && Path->Count < ArrayCount(Path->Points))
        {
            Path->Times[Path->Count] = Cursor.Elapsed;
            Path->Points[Path->Count++] = Origin + (Ship.Position - Cursor.System.Bodies[Frame].Position);
            NextPoint = Cursor.Elapsed + Horizon / 3000;
        }
        if(Passed) break;
        if(Coarse)
        {
            real64 Limit = Cursor.System.Sources().LimitStep(Ship.Position, Ship.Velocity, 10800);
            Limit = fmin(Limit, 0.01 * Length(Ship.Position) / fmax(1, Length(Ship.Velocity)));
            Dt = fmax(200 * PlanetTick, Limit);
        }
        else
        {
            if(!Left)
            {
                Left = PlanetSubsteps(Cursor.System, Ship, PlanetWarpStep);
                Dt = PlanetWarpStep / Left;
            }
            --Left;
        }
        if(!Cursor.Advance(Earth, &Ship, Dt))
        {
            Path->Impact = true;
            return;
        }
    }
}

// Search the departure parking phase. Signed angular momentum at the pass
// distinguishes misses on opposite sides, even for trials that hit the disk.
internal maneuver_node
PlanPlanetDeparture(const game_state *State, transfer_progress *Progress,
                    maneuver_node Blocked, arrival_estimate *Arrival)
{
    transfer_route Trip = Route(State);
    const int Dest = Trip.Destination;
    real64 Now = State->SimulationSeconds;
    celestial_body Origin = SystemAtTime(Now).Bodies[Trip.Origin];
    real64 Period = MeasureOrbit(Origin, State->Ship).PeriodSeconds;
    v2 R = State->Ship.Position - Origin.Position;
    v2 V = State->Ship.Velocity - Origin.Velocity;
    real64 Sign = R.X * V.Y >= R.Y * V.X ? 1 : -1;
    celestial_body From = Registry.At(Now).Bodies[SolarIndex(Trip.Origin)];
    planet_seed Seeds[4] = {};
    for(int Days = 60; Days <= 480; Days += 5)
    {
        real64 Duration = Days * PlanetDay;
        celestial_body To = Registry.At(Now + Duration).Bodies[SolarIndex(Dest)];
        planet_seed Trial = PlanetSeed(From, To, Duration);
        if(!Trial.Cost || Length(Trial.Excess) < 0.1) continue;
        for(auto &Seed : Seeds)
        {
            if(!Seed.Cost || Trial.Cost < Seed.Cost)
            {
                planet_seed Old = Seed;
                Seed = Trial;
                Trial = Old;
                if(!Trial.Cost) break;
            }
        }
    }

    parking_coast Parking;
    Parking.Begin(State, 2 * Period);
    flight_prediction Path;
    int Attempt = 0;
    for(auto Seed : Seeds)
    {
        if(!Seed.Cost) break;
        real64 Excess = Length(Seed.Excess);
        real64 E = 1 + Length(R) * Excess * Excess / Origin.Mu;
        real64 Phase = Sign * (atan2(Seed.Excess.Y, Seed.Excess.X) - atan2(R.Y, R.X)) - acos(-1 / E);
        real64 When = remainder(Phase, 2 * Pi64) * Period / (2 * Pi64);
        if(When < 200) When += Period;
        real64 Prior = 0, PriorError = 0, Slope = 0;
        bool Coarse = true;
        for(int I = 0; I < 16; ++I)
        {
            if(Progress && Progress->Cancel.load()) return Blocked;
            if(Progress) Progress->Window.store(++Attempt);
            if(When < 60 || When > 2 * Period) break;
            Path.ReachedNode = Parking.Sample(When, &Path.AtNode);
            if(!Path.ReachedNode) break;
            celestial_body AtBurn = SystemAtTime(Now + When).Bodies[Trip.Origin];
            real64 Speed = sqrt(2 * Origin.Mu / Length(Path.AtNode.Position - AtBurn.Position) + Excess * Excess);
            real64 DV = 1000 * (Speed - Length(Path.AtNode.Velocity - AtBurn.Velocity));
            maneuver_preview Burn = TransferBurn(State, Path, DV, When, Parking);
            real64 Half = Burn.BurnSeconds * 0.5;
            if(!Burn.Valid || !Burn.Feasible || When < Half + 10) break;
            PlanetPass(Burn.After, FlightEpoch(State, When + Half), Dest, Seed.Duration, &Path, SunIndex, Progress, Coarse);
            if(!Path.TargetTime) break;
            real64 Error = PlanetMiss(Path, Trip);
            if(!Coarse && fabs(Error) < 3 && ArrivalFeasible(Path, Trip, FuelRemaining(State) - Burn.FuelKg))
            {
                *Arrival = {CaptureEstimateMS(Path, Dest), Path.TargetOffset, Path.TargetRelativeVelocity};
                maneuver_node Node = {When, DV};
                Node.Original = Burn;
                Node.ReferenceIndex = (uint8)Trip.Origin;
                Node.DeltaVMode = delta_v_mode::Transfer;
                Node.ArrivalSeconds = (real32)(Half + Path.TargetTime);
                return Node;
            }
            if(I && fabs(When - Prior) > 1.e-10) Slope = (Error - PriorError) / (When - Prior);
            Prior = When;
            PriorError = Error;
            if(Coarse && I && fabs(Error) < 5000)
            {
                Coarse = false;
                // A new step size changes the residual. Keep the coarse slope
                // until two evaluations use the same integration accuracy.
                Prior = When - 1;
                PriorError = Error - Slope;
            }
            When += fabs(Slope) < 1 ? 0.05 : fmax(-Period / 12, fmin(Period / 12, -Error / Slope));
        }
    }
    return Blocked;
}
