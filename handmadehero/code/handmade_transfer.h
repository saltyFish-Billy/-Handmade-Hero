// Common two-body transfer workflow. Propagation stays in the Earth inertial frame.
internal const char *
DepartureIssue(const game_state *State, transfer_route RouteInfo)
{
    celestial_body Origin = SystemAtTime(State->SimulationSeconds).Bodies[RouteInfo.Origin];
    orbit_info Orbit = MeasureOrbit(Origin, State->Ship);
    if(State->LegacyStaticMap || !Orbit.Bound || Orbit.PeriapsisKm <= Origin.RadiusKm)
        return "NEED SAFE PARKING ORBIT";
    if(Orbit.ApoapsisKm > (RouteInfo.Origin == MoonIndex ? CaptureRangeKm : 20000))
        return "PARKING ORBIT TOO HIGH";
    if(Orbit.Eccentricity > 0.02) return "CIRCULARIZE FIRST";
    if(MaxThrustN <= 0 || FuelRemaining(State) <= 0) return "CHECK ENGINE AND FUEL";
    return nullptr;
}

internal bool
ArrivalFeasible(const flight_prediction &Path, transfer_route RouteInfo, real64 RemainingFuel)
{
    if(Path.TargetTime <= 300 || Path.TargetTime >= Path.Duration() ||
       fabs(Path.TargetRange - RouteInfo.TargetRadius()) > 50) return false;
    real64 Circular = sqrt(EpochSystem.Bodies[RouteInfo.Destination].Mu / Path.TargetRange);
    real64 Brake = 1000 * (Path.TargetSpeed - Circular);
    return Brake > 0 && Brake <= RemainingDeltaVMS(RemainingFuel);
}

// Locate the inbound radial velocity zero relative to the destination.
internal maneuver_node
PlanCapture(const game_state *State)
{
    maneuver_node Result = {};
    Result.DeltaVMode = delta_v_mode::Capture;
    Result.Held = true;
    Result.Pilot = pilot_mode::Blocked;
    if(State->LegacyStaticMap) return Result;
    flight_cursor Cursor(FlightEpoch(State));
    spacecraft Ship = State->Ship;
    auto Destination = [&]() -> const celestial_body & {
        return Route(State).Destination == MoonIndex ? Cursor.Moon : Earth;
    };
    auto Radial = [&]() {
        return Dot(Ship.Position - Destination().Position, Ship.Velocity - Destination().Velocity);
    };
    real64 Prev = Radial();
    for(int I = 0; Prev < 0 && I < 7200; ++I)
    {
        flight_cursor Before = Cursor;
        spacecraft Start = Ship;
        if(!Cursor.Advance(Earth, &Ship, 1.0)) break;
        real64 Next = Radial();
        if(Next >= 0)
        {
            Cursor = Before;
            Ship = Start;
            if(!Cursor.Advance(Earth, &Ship, -Prev / (Next - Prev))) break;
            const celestial_body &Target = Destination();
            real64 R = Length(Ship.Position - Target.Position);
            real64 DV = 1000 * (sqrt(Target.Mu / R) - Length(Ship.Velocity - Target.Velocity));
            if(DV >= 0 || R < Target.RadiusKm + 10) break;
            flight_prediction Path = {};
            Path.ReachedNode = true;
            Path.AtNode = Ship;
            Result.Original = PreviewManeuver(Target, Path, DV, FuelRemaining(State));
            Result.MoonRelative = Route(State).Destination == MoonIndex;
            Result.Seconds = Cursor.Elapsed;
            Result.DeltaVMS = DV;
            Result.Held = false;
            Result.Pilot = pilot_mode::Manual;
            break;
        }
        Prev = Next;
    }
    return Result;
}

// Match the pilot's accelerated coast to ignition and fixed inertial heading.
// Integrate the powered arc with changing mass instead of an instantaneous kick.
internal maneuver_preview
TransferBurn(const game_state *State, const flight_prediction &Path, real64 DV, real64 When)
{
    real64 Fuel = FuelRemaining(State);
    celestial_body Origin = SystemAtTime(State->SimulationSeconds + When).Bodies[Route(State).Origin];
    maneuver_preview Plan = PreviewManeuver(Origin, Path, DV, Fuel);
    if(!Plan.Valid || !Plan.Feasible) return Plan;
    spacecraft Ship = State->Ship;
    flight_cursor Cursor(FlightEpoch(State));
    real64 Start = When - Plan.BurnSeconds * 0.5;
    for(real64 Left = Start; Left > 0; Left -= 200.0 / 120)
        if(!Cursor.Advance(Earth, &Ship, fmin(Left, 200.0 / 120))) return {};
    real64 Dt = Plan.BurnSeconds / 128;
    for(int I = 0; I < 128; ++I)
    {
        engine_burn Burn = PlanBurn(Fuel, MaxThrustN, Dt);
        Cursor.Advance(Earth, &Ship, Dt, Plan.Direction * Burn.AccelKmS2);
        Fuel -= Burn.FuelKg;
    }
    Plan.After = Ship;
    Plan.Orbit = MeasureOrbit(Route(State).Origin == MoonIndex ? Cursor.Moon : Earth, Ship);
    Plan.Impact = false;
    return Plan;
}

// Search one parking orbit for a departure. Refine the first safe flank
// of the closest approach rather than aiming for the lunar centre.
internal maneuver_node
PlanTransfer(const game_state *State)
{
    maneuver_node Result = {};
    Result.DeltaVMode = delta_v_mode::Transfer;
    Result.Held = true;
    Result.Pilot = pilot_mode::Blocked;
    transfer_route Trip = Route(State);
    if(DepartureIssue(State, Trip)) return Result;
    celestial_body Origin = SystemAtTime(State->SimulationSeconds).Bodies[Trip.Origin];
    orbit_info Orbit = MeasureOrbit(Origin, State->Ship);
    flight_prediction Path;
    real64 BestError = 1.e30;
    auto Trial = [&](real64 When, real64 Aim)
    {
        PredictFlight(Earth, &Path, State->Ship, When, FlightEpoch(State), Trip.Origin == MoonIndex ? &Origin : nullptr, true);
        if(!Path.ReachedNode) return 1.e30;
        real64 DV = 0;
        celestial_body AtBurn = SystemAtTime(State->SimulationSeconds + When).Bodies[Trip.Origin];
        v2 R = Path.AtNode.Position - AtBurn.Position;
        v2 V = Path.AtNode.Velocity - AtBurn.Velocity;
        // From a primary, raise apoapsis. From a satellite, escape with a
        // chosen excess speed. The same phase search targets both arrivals.
        if(Trip.Origin == EarthIndex)
            SolveNodeDeltaV(R, V, Aim, AtBurn.Mu, &DV);
        else
            DV = 1000 * (sqrt(2 * AtBurn.Mu / Length(R) + Aim * Aim) - Length(V));
        if(DV <= 0) return 1.e30;
        maneuver_preview Plan = TransferBurn(State, Path, DV, When);
        if(!Plan.Valid || !Plan.Feasible || When < Plan.BurnSeconds * 0.5 + 10) return 1.e30;
        real64 Cutoff = When + Plan.BurnSeconds * 0.5;
        PredictFlight(Earth, &Path, Plan.After, 0, FlightEpoch(State, Cutoff), nullptr, false, Trip.Destination);
        real64 Height = Path.TargetRange - EpochSystem.Bodies[Trip.Destination].RadiusKm;
        real64 Error = fabs(Height - Trip.AltitudeKm);
        if(Error < BestError && ArrivalFeasible(Path, Trip, FuelRemaining(State) - Plan.FuelKg))
        {
            BestError = Error;
            Result = {When, DV};
            Result.DeltaVMode = delta_v_mode::Transfer;
            Result.Original = Plan;
            Result.MoonRelative = Trip.Origin == MoonIndex;
            Result.ArrivalSeconds = (real32)(Cutoff - When + Path.TargetTime);
        }
        return Height;
    };
    for(int Attempt = 0; Attempt < 2 && BestError > 30; ++Attempt)
    {
        real64 Aim = Trip.Origin == EarthIndex ? (Attempt == 0 ? 490000.0 : 620000.0)
                                                : (Attempt == 0 ? 0.95 : 1.15);
        real64 Step = (Orbit.PeriodSeconds - 120) / 28;
        real64 Center = 0, Low = 1.e30;
        for(int I = 0; I <= 28; ++I)
        {
            real64 Time = 120 + I * Step;
            real64 Height = Trial(Time, Aim);
            if(Height < Low) { Low = Height; Center = Time; }
        }
        if(!Center) continue;
        real64 A = fmax(120, Center - Step), B = fmin(Orbit.PeriodSeconds, Center + Step);
        for(int I = 0; I < 14 && Low > Trip.AltitudeKm; ++I)
        {
            real64 Left = A + (B-A)/3, Right = B - (B-A)/3;
            real64 L = Trial(Left, Aim), R = Trial(Right, Aim);
            if(L < Low) { Low = L; Center = Left; }
            if(R < Low) { Low = R; Center = Right; }
            if(L < R) B = Right; else A = Left;
        }
        if(Low > Trip.AltitudeKm) continue;
        // A grazing interval can span several samples. Bracket an actual
        // crossing on either side before bisecting the departure time.
        for(int Side = -1; Side <= 1 && BestError > 5; Side += 2)
        {
            real64 Inside = Center;
            for(int J = 1; J <= 8; ++J)
            {
                real64 Outside = Center + Side * J * Step;
                if(Outside < 120 || Outside > Orbit.PeriodSeconds) break;
                if(Trial(Outside, Aim) <= Trip.AltitudeKm)
                {
                    Inside = Outside;
                    continue;
                }
                for(int I = 0; I < 16 && BestError > 5; ++I)
                {
                    real64 Mid = (Inside + Outside) * 0.5;
                    if(Trial(Mid, Aim) > Trip.AltitudeKm) Outside = Mid; else Inside = Mid;
                }
                break;
            }
        }
    }
    if(BestError > 50)
    {
        Result = {};
        Result.DeltaVMode = delta_v_mode::Transfer;
        Result.Held = true;
        Result.Pilot = pilot_mode::Blocked;
    }
    return Result;
}

// Resolve the first inbound periapsis with shorter steps than the display polyline.
// Start far from both bodies and shorten the step near either gravity well.
internal real64
MidcourseMiss(spacecraft Ship, flight_epoch Epoch, transfer_route Trip, real64 *ETA)
{
    flight_cursor Cursor(Epoch);
    const celestial_body &Target = Trip.Destination == MoonIndex ? Cursor.Moon : Earth;
    *ETA = 0;
    while(Cursor.Elapsed < MaxPredictionSeconds)
    {
        real64 Range = Length(Ship.Position - Target.Position);
        real64 Nearest = fmin(Length(Ship.Position - Earth.Position), Length(Ship.Position - Cursor.Moon.Position));
        real64 Dt = Nearest > 60000 ? 30.0 : Nearest > 20000 ? 5.0 : 1.0;
        real64 Before = Dot(Ship.Position - Target.Position, Ship.Velocity - Target.Velocity);
        if(!Cursor.Advance(Earth, &Ship, Dt)) break;
        real64 After = Dot(Ship.Position - Target.Position, Ship.Velocity - Target.Velocity);
        if(Range < Trip.CaptureRange() && Before < 0 && After >= 0)
        {
            *ETA = Cursor.Elapsed - Dt * After / (After - Before);
            return Length(Ship.Position - Target.Position) - Trip.TargetRadius();
        }
    }
    return 0; // ETA stays zero for a collision or an unresolved pass.
}

internal void
CheckMidcourse(game_state *State)
{
    maneuver_node &Node = State->Node;
    Node.CheckedMidcourse = true;
    transfer_route Trip = Route(State);
    constexpr real64 Lead = 120;
    flight_cursor Cursor(FlightEpoch(State));
    flight_prediction Path = {};
    Path.AtNode = State->Ship;
    for(int I = 0; I < (int)Lead; ++I)
        if(!Cursor.Advance(Earth, &Path.AtNode, 1)) return;
    Path.ReachedNode = true;
    flight_epoch Epoch = FlightEpoch(State, Lead);
    real64 ETA;
    real64 Error = MidcourseMiss(Path.AtNode, Epoch, Trip, &ETA);
    if(ETA < 900 || fabs(Error) < 1) return;
    real64 Fuel = FuelRemaining(State);
    maneuver_preview Probe = PreviewManeuver(Earth, Path, 0.01, Fuel);
    real64 Response = MidcourseMiss(Probe.After, Epoch, Trip, &ETA) - Error;
    if(!ETA || fabs(Response) < 0.001) return;
    real64 DV = -0.01 * Error / Response;
    if(fabs(DV) > 5 || fabs(DV) < 0.00001) return;
    maneuver_preview Plan = PreviewManeuver(Earth, Path, DV, Fuel);
    if(!Plan.Valid || !Plan.Feasible || Plan.Impact) return;
    real64 Residual = MidcourseMiss(Plan.After, Epoch, Trip, &ETA);
    if(ETA < 900 || fabs(Residual) > 0.5 * fabs(Error)) return;
    flight_prediction Coast;
    PredictFlight(Earth, &Coast, Plan.After, 0, Epoch, nullptr, false, Trip.Destination);
    if(!ArrivalFeasible(Coast, Trip, Fuel - Plan.FuelKg)) return;
    real32 Uncorrected = (real32)(Node.Seconds + Node.ArrivalSeconds - Lead);
    Node = {Lead, DV};
    Node.DeltaVMode = delta_v_mode::Correction;
    Node.Original = Plan;
    Node.ArrivalSeconds = Uncorrected;
    Node.CorrectionErrorKm = (real32)Error;
    Node.CheckedMidcourse = true;
    State->WaitForWarpRelease = true;
}
