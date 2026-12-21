#pragma once

// Follow the same moving bodies as live flight. Near Earth use the warp
// integrator's step, then let the distance to each gravity source set the step.
struct solar_pass
{
    real64 Seconds, CircularizeMS;
    bool Reached;
};

internal v2
SolarCorrection(const celestial_body &Sun, spacecraft Ship)
{
    v2 R = Ship.Position - Sun.Position;
    v2 V = Ship.Velocity - Sun.Velocity;
    v2 Circular = CircularVelocity(R, Sun.Mu);
    if(Dot(V, Circular) < 0) Circular = Circular * -1;
    return Circular - V;
}

internal solar_pass
SolarPass(spacecraft Ship, flight_epoch Epoch, real64 Goal, flight_prediction *Path = nullptr,
          int Frame = SunIndex, transfer_progress *Progress = nullptr)
{
    flight_cursor Cursor(Epoch);
    const celestial_body &Sun = Cursor.System.Bodies[SunIndex];
    v2 Anchor = Cursor.System.Bodies[Frame].Position;
    real64 Previous = Length(Ship.Position - Sun.Position) - Goal;
    if(Path)
    {
        Path->Count = 0;
        Path->Impact = false;
        Path->TargetTime = 0;
    }
    constexpr real64 Day = 86400;
    real64 NextPoint = 0;
    // Bound both elapsed time and work for failed escapes.
    for(int I = 0; I < 30000 && Cursor.Elapsed < 420 * Day; ++I)
    {
        if(Progress && Progress->Cancel.load()) return {};
        real64 Distance = Length(Ship.Position);
        real64 Dt = Distance < 60000 ? parking_coast::Step :
                    fmin(3600, 0.003 * Distance / fmax(1, Length(Ship.Velocity)));
        Dt = Cursor.System.Sources().LimitStep(Ship.Position, Ship.Velocity, Dt);
        flight_cursor Before = Cursor;
        spacecraft Start = Ship;
        if(!Cursor.Advance(Earth, &Ship, Dt))
        {
            if(Path) Path->Impact = true;
            return {};
        }
        real64 Error = Length(Ship.Position - Sun.Position) - Goal;
        bool Crossing = Error * Previous <= 0 && Length(Ship.Position) > 1600000;
        if(Crossing)
        {
            real64 Fraction = Previous == Error ? 1 : Previous / (Previous - Error);
            Cursor = Before;
            Ship = Start;
            if(!Cursor.Advance(Earth, &Ship, Dt * Fraction)) return {};
        }
        if(Path && (Crossing || Cursor.Elapsed >= NextPoint) && Path->Count < ArrayCount(Path->Points))
        {
            Path->Times[Path->Count] = Cursor.Elapsed;
            Path->Points[Path->Count++] = Anchor + (Ship.Position - Cursor.System.Bodies[Frame].Position);
            NextPoint = Cursor.Elapsed + Day / 8;
        }
        if(Crossing)
        {
            if(Path)
            {
                Path->TargetTime = Cursor.Elapsed;
                Path->TargetRange = Goal;
                Path->TargetPosition = Ship.Position;
            }
            return {Cursor.Elapsed, 1000 * Length(SolarCorrection(Sun, Ship)), true};
        }
        if(Cursor.Elapsed > 12 * Day && Length(Ship.Position) < 800000) return {};
        Previous = Error;
    }
    return {};
}

internal bool
SolarBudget(solar_pass Pass, real64 Remaining)
{
    return Pass.Reached && Pass.Seconds > 600 && Pass.CircularizeMS <= RemainingDeltaVMS(Remaining);
}

internal maneuver_node
PlanSolarDeparture(const game_state *State, transfer_progress *Progress, maneuver_node Blocked,
                   real64 *CaptureMS)
{
    transfer_route Trip = Route(State);
    if(Trip.Origin != EarthIndex) return Blocked;
    real64 Goal = Trip.TargetRadius();
    celestial_body Sun = SystemAtTime(State->SimulationSeconds).Bodies[SunIndex];
    real64 Radius = Length(Sun.Position);
    real64 TransferSpeed = sqrt(2 * Sun.Mu / Radius * Goal / (Goal + Radius));
    real64 Excess = fabs(TransferSpeed - Length(Sun.Velocity));
    orbit_info ParkingOrbit = MeasureOrbit(Earth, State->Ship);
    parking_coast Parking;
    Parking.Begin(State, ParkingOrbit.PeriodSeconds + 120);
    flight_prediction Path;
    maneuver_node Best = Blocked;
    real64 BestCost = 1.e30;
    real64 Fuel = FuelRemaining(State);
    auto Try = [&](real64 When, real64 ExcessSpeed)
    {
        Path.ReachedNode = Parking.Sample(When, &Path.AtNode);
        if(!Path.ReachedNode) return false;
        real64 R = Length(Path.AtNode.Position);
        real64 DV = 1000 * (sqrt(2 * Earth.Mu / R + ExcessSpeed * ExcessSpeed) - Length(Path.AtNode.Velocity));
        maneuver_preview Burn = TransferBurn(State, Path, DV, When, Parking);
        if(!Burn.Valid || !Burn.Feasible || When < 10 + Burn.BurnSeconds * 0.5) return false;
        real64 Half = Burn.BurnSeconds * 0.5;
        solar_pass Pass = SolarPass(Burn.After, FlightEpoch(State, When + Half), Goal, nullptr, SunIndex, Progress);
        if(!SolarBudget(Pass, Fuel - Burn.FuelKg)) return false;
        real64 Cost = DV + Pass.CircularizeMS;
        if(Cost < BestCost)
        {
            BestCost = Cost;
            *CaptureMS = Pass.CircularizeMS;
            Best = {When, DV};
            Best.DeltaVMode = delta_v_mode::Transfer;
            Best.ReferenceIndex = EarthIndex;
            Best.Original = Burn;
            Best.ArrivalSeconds = (real32)(Half + Pass.Seconds);
        }
        return true;
    };
    // Escape heading depends on parking phase. Compare the complete pair of
    // burns and refine the lowest-cost approach to the requested solar circle.
    constexpr int Samples = 20;
    real64 Step = ParkingOrbit.PeriodSeconds / Samples;
    for(int Pass = 0; Pass < 3 && Best.Held; ++Pass)
    {
        real64 Speed = fmax(1.6, Excess + 0.45) + Pass * 1.0;
        for(int I = 0; I < Samples; ++I)
        {
            if(Progress && Progress->Cancel.load()) return Blocked;
            if(Progress) Progress->Window.store(Pass * Samples + I + 1);
            Try(120 + Step * I, Speed);
        }
        if(Best.Held) continue;
        for(int I = 0; I < 6; ++I)
        {
            if(Progress && Progress->Cancel.load()) return Blocked;
            Step *= 0.5;
            real64 Center = Best.Seconds;
            if(Center - Step >= 120) Try(Center - Step, Speed);
            Try(Center + Step, Speed);
        }
    }
    return Best;
}

// Circularize at the actual arrival state. A radius crossing can have radial
// velocity, so a purely prograde or retrograde burn would leave an ellipse.
internal maneuver_node
PlanSolarCapture(const game_state *State, maneuver_node Blocked)
{
    flight_cursor Cursor(FlightEpoch(State));
    spacecraft Ship = State->Ship;
    const celestial_body &Sun = Cursor.System.Bodies[SunIndex];
    real64 Fuel = FuelRemaining(State);
    real64 DV = 1000 * Length(SolarCorrection(Sun, Ship));
    real64 Flow = FuelFlowKgPerSecond(MaxThrustN);
    if(Flow <= 0 || DV < 0.005) return Blocked;
    real64 Duration = FuelForDeltaV(DryMassKg + Fuel, DV, ExhaustVelocityMS) / Flow;
    real64 Lead = 30 + Duration * 0.5;
    const maneuver_node &Node = State->Node;
    real64 ETA = Node.IsTransfer() ? Node.Seconds + Node.ArrivalSeconds : Node.Seconds;
    real64 Wait = ETA >= Lead && ETA <= 600 ? ETA : Lead;
    if(!Cursor.Advance(Earth, &Ship, Wait)) return Blocked;
    if(fabs(Length(Ship.Position - Sun.Position) - Route(State).TargetRadius()) > 0.0005 * AU)
        return Blocked;
    v2 Change = SolarCorrection(Sun, Ship);
    DV = 1000 * Length(Change);
    flight_prediction Path;
    Path.ReachedNode = true;
    Path.AtNode = Ship;
    maneuver_preview Plan = PreviewManeuver(Sun, Path, DV, Fuel);
    if(!Plan.Valid || !Plan.Feasible) return Blocked;
    Plan.Direction = NormalizeOrZero(Change);
    Plan.After = Ship;
    Plan.After.Velocity = Ship.Velocity + Change;
    Plan.Orbit = MeasureOrbit(Sun, Plan.After);
    Plan.Impact = !Plan.Orbit.Bound || Plan.Orbit.PeriapsisKm <= Sun.RadiusKm;
    maneuver_node Result = {Wait, DV};
    Result.ReferenceIndex = SunIndex;
    Result.DeltaVMode = delta_v_mode::Capture;
    Result.Original = Plan;
    return Result;
}
