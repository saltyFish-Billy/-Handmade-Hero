// Classify only direct legs. Crossing more than one hierarchy level needs a staged plan.
enum class transfer_kind { Outbound, Inbound, Sibling, Unsupported };

template<int Count>
constexpr transfer_kind
TransferKind(const body_registry<Count> &System, int From, int To)
{
    if(From == To || From < 0 || From >= Count || To < 0 || To >= Count)
        return transfer_kind::Unsupported;
    int A = From ? System.Links[From - 1].Parent : -1;
    int B = To ? System.Links[To - 1].Parent : -1;
    if(B == From) return transfer_kind::Outbound;
    if(A == To) return transfer_kind::Inbound;
    return A == B ? transfer_kind::Sibling : transfer_kind::Unsupported;
}

struct departure_search
{
    transfer_kind Kind;
    real64 Seeds[4]; // outbound apoapsis (km), otherwise hyperbolic excess speed (km/s)
    int Count;
};

template<int Count>
internal departure_search
DepartureSearch(const body_registry<Count> &System, transfer_route Trip)
{
    departure_search Search = {};
    Search.Kind = TransferKind(System, Trip.Origin, Trip.Destination);
    if(Search.Kind == transfer_kind::Unsupported) return Search;
    bool Outbound = Search.Kind == transfer_kind::Outbound;
    int Child = Outbound ? Trip.Destination : Trip.Origin;
    const orbit_link &Link = System.Links[Child - 1];
    real64 Mu = System.Epoch.Bodies[Link.Parent].Mu;
    real64 A = Link.Orbit.SemiMajorKm;
    real64 Circular = sqrt(Mu / A);
    real64 Hill = A * cbrt(System.Epoch.Bodies[Child].Mu / (3 * Mu));
    if(Outbound)
    {
        // Allow the outbound arc to cross the satellite's orbit at any anomaly.
        real64 Far = A * (1 + Link.Orbit.Eccentricity);
        Search.Seeds[0] = Far + Hill;
        Search.Seeds[1] = Far + 3 * Hill;
        Search.Count = 2;
    }
    else
    {
        bool Inbound = Search.Kind == transfer_kind::Inbound;
        real64 B = Inbound ? System.Epoch.Bodies[Trip.Destination].RadiusKm + Trip.AltitudeKm : System.Links[Trip.Destination - 1].Orbit.SemiMajorKm;
        // Vis-viva at the departure end of the common-parent transfer ellipse.
        real64 Excess = fabs(Circular * (sqrt(2 * B / (A + B)) - 1));
        real64 HillSpeed = Circular * Hill / A;
        if(Inbound)
        {
            Search.Seeds[0] = Excess + HillSpeed;
            Search.Seeds[1] = Excess + 2 * HillSpeed;
            Search.Count = 2;
        }
        else
        {
            // Try a low-energy pass, then faster crossings for unfavorable phases.
            Search.Seeds[0] = Excess + 2 * HillSpeed;
            Search.Seeds[1] = Circular;
            Search.Seeds[2] = sqrt(2 * Mu / A);
            Search.Seeds[3] = Circular + sqrt(Mu / B);
            Search.Count = 4;
        }
    }
    return Search;
}

internal const char *
ParkingOrbitIssue(const celestial_body &Origin, const spacecraft &Ship)
{
    orbit_info Orbit = MeasureOrbit(Origin, Ship);
    if(!Orbit.Bound || Orbit.PeriapsisKm <= Origin.RadiusKm)
        return "NEED SAFE PARKING ORBIT";
    if(Orbit.ApoapsisKm > (Origin.Index == EarthIndex ? 20000 : BodyRange(Origin.Index)))
        return "PARKING ORBIT TOO HIGH";
    if(Orbit.Eccentricity > 0.02) return "CIRCULARIZE FIRST";
    return nullptr;
}

internal const char *
DepartureIssue(const game_state *State, transfer_route RouteInfo)
{
    if(RouteInfo.BeyondSatelliteHill()) return "OUTSIDE HILL SPHERE";
    if(TransferKind(Registry, SolarIndex(RouteInfo.Origin), SolarIndex(RouteInfo.Destination)) == transfer_kind::Unsupported)
        return "NEED INTERMEDIATE ORBIT";
    if(State->LegacyStaticMap) return "NEED SAFE PARKING ORBIT";
    celestial_body Origin = SystemAtTime(State->SimulationSeconds).Bodies[RouteInfo.Origin];
    if(const char *Issue = ParkingOrbitIssue(Origin, State->Ship)) return Issue;
    if(MaxThrustN <= 0 || FuelRemaining(State) <= 0) return "CHECK ENGINE AND FUEL";
    return nullptr;
}

// At closest approach the inbound speed is tangential. Solar radius crossings
// instead use SolarCorrection, which also removes radial velocity.
internal real64
CaptureEstimateMS(const flight_prediction &Path, int Destination)
{
    if(Path.Impact || Path.TargetTime <= 0 || Path.TargetTime >= Path.Duration() ||
       Path.TargetRange <= 0) return -1;
    real64 Circular = sqrt(EpochSystem.Bodies[Destination].Mu / Path.TargetRange);
    return 1000 * (Path.TargetSpeed - Circular);
}

internal bool
ArrivalFeasible(const flight_prediction &Path, transfer_route RouteInfo, real64 RemainingFuel)
{
    if(Path.TargetTime <= 300 ||
       fabs(Path.TargetRange - RouteInfo.TargetRadius()) > 50) return false;
    real64 Brake = CaptureEstimateMS(Path, RouteInfo.Destination);
    return Brake > 0 && Brake <= RemainingDeltaVMS(RemainingFuel);
}

internal maneuver_node PlanSolarCapture(const game_state *State, maneuver_node Blocked);

// Locate the inbound radial velocity zero relative to the destination.
internal maneuver_node
PlanCapture(const game_state *State)
{
    maneuver_node Result = {};
    Result.DeltaVMode = delta_v_mode::Capture;
    Result.Held = true;
    Result.Pilot = pilot_mode::Blocked;
    if(State->LegacyStaticMap || Route(State).BeyondSatelliteHill()) return Result;
    if(Route(State).Destination == SunIndex) return PlanSolarCapture(State, Result);
    flight_cursor Cursor(FlightEpoch(State));
    spacecraft Ship = State->Ship;
    auto Destination = [&]() -> const celestial_body & {
        return Cursor.System.Bodies[Route(State).Destination];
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
            Result.ReferenceIndex = (uint8)Route(State).Destination;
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

constexpr int DepartureWindows = 3;
constexpr real64 WindowToleranceKm = 5;

// Keep an immediate solution fast. Once the first window misses, compare
// both later windows before increasing the departure energy.
template<typename Search>
internal void
SearchDepartureWindows(real64 Period, int Attempts, Search TryWindow)
{
    for(int Attempt = 0; Attempt < Attempts; ++Attempt)
    {
        bool Found = false;
        for(int I = 0; I < DepartureWindows; ++I)
        {
            real64 Begin = fmax(120, I * Period);
            real64 End = fmin(MaxPredictionSeconds, (I + 1) * Period);
            if(End > Begin && TryWindow(Begin, End, Attempt))
            {
                if(I == 0) return;
                Found = true;
            }
        }
        if(Found) return;
    }
}

// Checkpoints lie on full warp steps, so fractional samples never perturb later ones.

struct parking_coast
{
    static constexpr int Capacity = 128 * DepartureWindows;
    static constexpr real64 Step = 200.0 / 120;
    spacecraft Points[Capacity];
    int Last, Stride;
    flight_epoch Epoch;

    void Begin(const game_state *State, real64 Period)
    {
        Epoch = FlightEpoch(State);
        Points[0] = State->Ship;
        Last = 0;
        Stride = (int)fmax(1, ceil(Period / (Step * (Capacity - 1))));
    }

    bool Sample(real64 Time, spacecraft *Ship)
    {
        if(Time < 0) return false;
        int Index = (int)fmin(Capacity - 1, floor(Time / (Step * Stride)));
        int Start = Index < Last ? Index : Last;
        *Ship = Points[Start];
        real64 Offset = Start * Stride * Step;
        flight_cursor Cursor({Epoch.SystemGravity, Epoch.Seconds + Offset});
        while(Last < Index)
        {
            for(int J = 0; J < Stride; ++J)
                if(!Cursor.Advance(Earth, Ship, Step)) return false;
            Points[++Last] = *Ship;
        }
        for(real64 Left = Time - Index * Stride * Step; Left > 0; Left -= Step)
            if(!Cursor.Advance(Earth, Ship, fmin(Left, Step))) return false;
        return true;
    }
};

// Match the pilot's accelerated coast to ignition and fixed inertial heading.
// Integrate the powered arc with changing mass instead of an instantaneous kick.
internal maneuver_preview
TransferBurn(const game_state *State, const flight_prediction &Path, real64 DV, real64 When, parking_coast &Parking)
{
    real64 Fuel = FuelRemaining(State);
    celestial_body Origin = SystemAtTime(State->SimulationSeconds + When).Bodies[Route(State).Origin];
    maneuver_preview Plan = PreviewManeuver(Origin, Path, DV, Fuel);
    if(!Plan.Valid || !Plan.Feasible) return Plan;
    spacecraft Ship;
    real64 Start = When - Plan.BurnSeconds * 0.5;
    if(!Parking.Sample(Start, &Ship)) return {};
    flight_cursor Cursor(FlightEpoch(State, Start));
    real64 Dt = Plan.BurnSeconds / 128;
    for(int I = 0; I < 128; ++I)
    {
        engine_burn Burn = PlanBurn(Fuel, MaxThrustN, Dt);
        if(!Cursor.Advance(Earth, &Ship, Dt, Plan.Direction * Burn.AccelKmS2)) return {};
        Fuel -= Burn.FuelKg;
    }
    Plan.After = Ship;
    Plan.Orbit = MeasureOrbit(Cursor.System.Bodies[Route(State).Origin], Ship);
    Plan.Impact = false;
    return Plan;
}

#include "handmade_solar.h"

struct arrival_estimate
{
    real64 CaptureMS;
    v2 Offset, RelativeVelocity;
};

#include "handmade_planet.h"

// Search successive parking orbits, keeping the absolute epoch for every trial.
internal maneuver_node
PlanTransfer(const game_state *State, transfer_progress *Progress, arrival_estimate *Arrival)
{
    maneuver_node Result = {};
    Result.DeltaVMode = delta_v_mode::Transfer;
    Result.Held = true;
    Result.Pilot = pilot_mode::Blocked;
    transfer_route Trip = Route(State);
    if(DepartureIssue(State, Trip)) return Result;
    if(Trip.Destination == SunIndex) return PlanSolarDeparture(State, Progress, Result, &Arrival->CaptureMS);
    if(PlanetTransfer(Trip)) return PlanPlanetDeparture(State, Progress, Result, Arrival);
    celestial_body Origin = SystemAtTime(State->SimulationSeconds).Bodies[Trip.Origin];
    orbit_info Orbit = MeasureOrbit(Origin, State->Ship);
    flight_prediction Path;
    departure_search Search = DepartureSearch(Registry, {SolarIndex(Trip.Origin), SolarIndex(Trip.Destination), Trip.AltitudeKm});
    parking_coast Parking;
    real64 Horizon = fmin(MaxPredictionSeconds, DepartureWindows * Orbit.PeriodSeconds);
    Parking.Begin(State, Horizon);
    real64 BestError = 1.e30;
    real64 BestCost = 1.e30;
    bool WindowFound = false;
    auto Trial = [&](real64 When, real64 Aim, bool Scan = false)
    {
        if(Progress && Progress->Cancel.load()) return 1.e30;
        Path.ReachedNode = Parking.Sample(When, &Path.AtNode);
        if(!Path.ReachedNode) return 1.e30;
        real64 DV = 0;
        celestial_body AtBurn = SystemAtTime(State->SimulationSeconds + When).Bodies[Trip.Origin];
        v2 R = Path.AtNode.Position - AtBurn.Position;
        v2 V = Path.AtNode.Velocity - AtBurn.Velocity;
        // From a parent, raise apoapsis. From a satellite, escape with a
        // chosen excess speed. The same phase search targets both arrivals.
        if(Search.Kind == transfer_kind::Outbound)
            SolveNodeDeltaV(R, V, Aim, AtBurn.Mu, &DV);
        else
            DV = 1000 * (sqrt(2 * AtBurn.Mu / Length(R) + Aim * Aim) - Length(V));
        if(DV <= 0) return 1.e30;
        maneuver_preview Plan = TransferBurn(State, Path, DV, When, Parking);
        if(!Plan.Valid || !Plan.Feasible || When < Plan.BurnSeconds * 0.5 + 10) return 1.e30;
        real64 Cutoff = When + Plan.BurnSeconds * 0.5;
        PredictFlight(Earth, &Path, Plan.After, 0, FlightEpoch(State, Cutoff), nullptr, false, Trip.Destination, true, Scan);
        real64 Height = Path.TargetRange - EpochSystem.Bodies[Trip.Destination].RadiusKm;
        if(Scan) return Height;
        real64 Error = fabs(Height - Trip.AltitudeKm);
        // Within the accuracy goal, compare departure plus estimated capture delta-v.
        if(!ArrivalFeasible(Path, Trip, FuelRemaining(State) - Plan.FuelKg)) return Height;
        real64 Cost = DV + CaptureEstimateMS(Path, Trip.Destination);
        if(Error <= WindowToleranceKm) WindowFound = true;
        if((BestError > WindowToleranceKm && Error < BestError) ||
           (Error <= WindowToleranceKm && Cost < BestCost))
        {
            BestCost = Cost;
            BestError = Error;
            *Arrival = {CaptureEstimateMS(Path, Trip.Destination), Path.TargetOffset, Path.TargetRelativeVelocity};
            Result = {When, DV};
            Result.DeltaVMode = delta_v_mode::Transfer;
            Result.Original = Plan;
            Result.ReferenceIndex = (uint8)Trip.Origin;
            Result.ArrivalSeconds = (real32)(Cutoff - When + Path.TargetTime);
        }
        return Height;
    };
    auto SearchWindow = [&](real64 Begin, real64 End, real64 Aim)
    {
        real64 Step = (End - Begin) / 28;
        real64 Center = 0, Low = 1.e30;
        for(int I = 0; I <= 28; ++I)
        {
            real64 Time = Begin + I * Step;
            real64 Height = Trial(Time, Aim, true);
            if(Height < Low) { Low = Height; Center = Time; }
        }
        if(!Center) return;
        real64 A = fmax(Begin, Center - Step), B = fmin(End, Center + Step);
        // Golden-section refinement reuses one sample per iteration.
        constexpr real64 Fraction = 0.6180339887498948;
        real64 Left = B - Fraction * (B - A), Right = A + Fraction * (B - A);
        real64 L = Trial(Left, Aim, true), R = Trial(Right, Aim, true);
        for(int I = 0; I < 15 && Low > Trip.AltitudeKm; ++I)
        {
            if(L < Low) { Low = L; Center = Left; }
            if(R < Low) { Low = R; Center = Right; }
            if(L < R)
            {
                B = Right; Right = Left; R = L;
                Left = B - Fraction * (B - A);
                L = Trial(Left, Aim, true);
            }
            else
            {
                A = Left; Left = Right; L = R;
                Right = A + Fraction * (B - A);
                R = Trial(Right, Aim, true);
            }
        }
        // Resolve possible drift of the coarse minimum before bracketing.
        Low = Trial(Center, Aim);
        for(int Side = -1; Side <= 1 && Low > Trip.AltitudeKm; Side += 2)
        {
            real64 Time = Center + Side * Step / 32;
            if(Time < Begin || Time > End) continue;
            real64 H = Trial(Time, Aim);
            if(H <= Trip.AltitudeKm) { Center = Time; Low = H; }
        }
        if(Low > Trip.AltitudeKm) return;
        // A grazing interval can span several samples. Bracket an actual
        // crossing on either side before bisecting the departure time.
        for(int Side = -1; Side <= 1 && !WindowFound; Side += 2)
        {
            real64 Inside = Center;
            for(int J = 1; J <= 8; ++J)
            {
                real64 Outside = Center + Side * J * Step;
                Outside = fmax(Begin, fmin(End, Outside));
                if(Outside == Inside) break;
                if(Trial(Outside, Aim) <= Trip.AltitudeKm)
                {
                    Inside = Outside;
                    continue;
                }
                for(int I = 0; I < 16 && !WindowFound; ++I)
                {
                    real64 Mid = (Inside + Outside) * 0.5;
                    if(Trial(Mid, Aim) > Trip.AltitudeKm) Outside = Mid; else Inside = Mid;
                }
                break;
            }
        }
    };
    SearchDepartureWindows(Orbit.PeriodSeconds, Search.Count, [&](real64 Begin, real64 End, int Attempt)
    {
        if(Progress)
        {
            if(Progress->Cancel.load()) return true;
            int Pass = (int)floor(Begin / Orbit.PeriodSeconds + 0.5);
            Progress->Window.store(Attempt * DepartureWindows + Pass + 1);
        }
        WindowFound = false;
        SearchWindow(Begin, End, Search.Seeds[Attempt]);
        return WindowFound;
    });
    return Result;
}

internal flight_plan
BuildItinerary(const game_state *State)
{
    flight_plan Plan = {};
    Plan.StartSeconds = State->SimulationSeconds;
    if(!TransferSelected(State)) return Plan;
    int From = State->DepartureIndex;
    int Goal = TargetIndex(State->Target);
    while(From != Goal && Plan.Count < ArrayCount(Plan.Legs))
    {
        transfer_route Leg = NextLeg(Registry, SolarIndex(From), SolarIndex(Goal), FinalAltitudeKm(State));
        int To = FlightIndex(Leg.Destination);
        Plan.Legs[Plan.Count++].Trip = {From, To, Leg.AltitudeKm};
        From = To;
    }
    return Plan;
}

// Only P commits the preview. Store each leg's own altitude (or solar radius)
// so subsequent target cycling and altitude edits cannot alter earlier stops.
internal void
AppendDestination(game_state *State)
{
    if(!TransferSelected(State)) return;
    int From = State->LegCount ? TargetIndex(State->Legs[State->LegCount - 1].Target) : State->DepartureIndex;
    if(From == TargetIndex(State->Target)) return;
    game_state Preview = *State;
    Preview.DepartureIndex = (uint8)From;
    flight_plan Added = BuildItinerary(&Preview);
    if(State->LegCount + Added.Count > (int)ArrayCount(State->Legs)) return;
    for(int I = 0; I < Added.Count; ++I)
    {
        transfer_route Trip = Added.Legs[I].Trip;
        uint16 Setting = I + 1 == Added.Count ? State->ArrivalSetting : (uint16)Trip.AltitudeKm;
        State->Legs[State->LegCount++] = {(uint8)Trip.Origin, TargetCode(Trip.Destination), Setting};
    }
    // Start a blank draft at the confirmed destination. M still selects leg 0.
    State->DepartureIndex = (uint8)TargetIndex(State->Target);
    State->Target = 0;
    State->ArrivalSetting = 0;
}

internal void
SelectLeg(game_state *State, confirmed_leg Leg)
{
    State->DepartureIndex = Leg.Origin;
    State->Target = Leg.Target;
    State->ArrivalSetting = Leg.Setting;
}

internal void
AdvancePlan(game_state *State)
{
    --State->LegCount;
    for(int I = 0; I < State->LegCount; ++I) State->Legs[I] = State->Legs[I + 1];
    if(State->LegCount)
    {
        SelectLeg(State, State->Legs[0]);
        State->Node = {}; // Wait for M and Enter at the next stop.
    }
}

internal flight_plan
ConfirmedItinerary(const game_state *State)
{
    flight_plan Plan = {};
    Plan.StartSeconds = State->SimulationSeconds;
    game_state Preview = *State;
    for(int I = 0; I < State->LegCount; ++I)
    {
        SelectLeg(&Preview, State->Legs[I]);
        Plan.Legs[Plan.Count++].Trip = Route(&Preview);
    }
    return Plan;
}

// Model the capture as an impulse at closest approach. Keep the incoming
// sense of rotation, even for a retrograde return to Earth.
internal void
ForecastStop(game_state *State, const planned_leg &Leg, real64 DepartureFuelKg, arrival_estimate Arrival)
{
    State->SimulationSeconds += Leg.Seconds;
    State->FuelUsedKg += DepartureFuelKg;
    State->FuelUsedKg += FuelForDeltaV(DryMassKg + FuelRemaining(State), Arrival.CaptureMS, ExhaustVelocityMS);
    State->DepartureIndex = (uint8)Leg.Trip.Destination;
    celestial_body Stop = SystemAtTime(State->SimulationSeconds).Bodies[State->DepartureIndex];
    v2 Tangent = CircularVelocity(Arrival.Offset, Stop.Mu);
    if(Dot(Tangent, Arrival.RelativeVelocity) < 0) Tangent = Tangent * -1;
    State->Ship = {Stop.Position + Arrival.Offset, Stop.Velocity + Tangent};
    State->Node = {};
}

// Keep the selected destination. Only the first node goes to the pilot.
internal maneuver_node
PlanJourney(const game_state *State, flight_plan *Plan, transfer_progress *Progress)
{
    *Plan = ConfirmedItinerary(State);
    if(!Plan->Count)
    {
        arrival_estimate Arrival = {};
        return PlanTransfer(State, Progress, &Arrival);
    }
    game_state Forecast = *State;
    maneuver_node First = {};
    for(int I = 0; I < Plan->Count; ++I)
    {
        if(Progress)
        {
            if(Progress->Cancel.load()) break;
            Progress->Window.store(0);
            Progress->Leg.store(I + 1);
        }
        SelectLeg(&Forecast, State->Legs[I]);
        planned_leg &Leg = Plan->Legs[I];
        arrival_estimate Arrival = {};
        maneuver_node Node = PlanTransfer(&Forecast, Progress, &Arrival);
        if(!I) First = Node;
        if(Node.Held || !Node.Original.Valid || (Progress && Progress->Cancel.load())) break;
        Leg.Seconds = Node.Seconds + Node.ArrivalSeconds;
        Leg.DeltaVMS = fabs(Node.DeltaVMS) + Arrival.CaptureMS;
        ++Plan->Solved;
        if(I + 1 == Plan->Count) break;

        ForecastStop(&Forecast, Leg, Node.Original.FuelKg, Arrival);
    }
    return First;
}

// Resolve the first inbound periapsis with shorter steps than the display polyline.
// Start far from both bodies and shorten the step near either gravity well.
internal real64
MidcourseMiss(spacecraft Ship, flight_epoch Epoch, transfer_route Trip, real64 *ETA)
{
    flight_cursor Cursor(Epoch);
    const celestial_body &Target = Cursor.System.Bodies[Trip.Destination];
    *ETA = 0;
    while(Cursor.Elapsed < MaxPredictionSeconds)
    {
        real64 Range = Length(Ship.Position - Target.Position);
        real64 Nearest = Cursor.System.NearestDistance(Ship.Position);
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
    // Near a turning point a tangential impulse can have very little effect
    // on miss distance. Probe both in-plane axes and use the stronger response.
    auto Impulse = [&](v2 Axis, real64 Amount)
    {
        maneuver_preview P = PreviewManeuver(Earth, Path, Amount, Fuel);
        P.Direction = Axis * (Amount < 0 ? -1.0 : 1.0);
        P.After.Velocity = Path.AtNode.Velocity + Axis * (0.001 * Amount);
        P.Orbit = MeasureOrbit(Earth, P.After);
        P.Impact = P.Orbit.Bound && P.Orbit.PeriapsisKm <= Earth.RadiusKm;
        return P;
    };
    v2 Along = NormalizeOrZero(Path.AtNode.Velocity - Earth.Velocity);
    v2 Across = {-Along.Y, Along.X};
    v2 Axis = Along;
    real64 Response = MidcourseMiss(Impulse(Along, 0.01).After, Epoch, Trip, &ETA) - Error;
    if(!ETA) Response = 0;
    real64 CrossResponse = MidcourseMiss(Impulse(Across, 0.01).After, Epoch, Trip, &ETA) - Error;
    if(ETA && fabs(CrossResponse) > fabs(Response))
    {
        Response = CrossResponse;
        Axis = Across;
    }
    if(fabs(Response) < 0.001) return;
    real64 DV = -0.01 * Error / Response;
    if(fabs(DV) > 5 || fabs(DV) < 0.00001) return;
    maneuver_preview Plan = Impulse(Axis, DV);
    if(!Plan.Valid || !Plan.Feasible) return;
    real64 Residual = MidcourseMiss(Plan.After, Epoch, Trip, &ETA);
    if(ETA < 900 || fabs(Residual) > 0.5 * fabs(Error)) return;
    flight_prediction Coast;
    PredictFlight(Earth, &Coast, Plan.After, 0, Epoch, nullptr, false, Trip.Destination, true);
    // The osculating Earth periapsis may occur after capture. Both the
    // fine pass and the plotted coast must actually reach a safe encounter.
    if(!ArrivalFeasible(Coast, Trip, Fuel - Plan.FuelKg)) return;
    Plan.Impact = false;
    real32 Uncorrected = (real32)(Node.Seconds + Node.ArrivalSeconds - Lead);
    Node = {Lead, DV};
    Node.DeltaVMode = delta_v_mode::Correction;
    Node.Original = Plan;
    Node.ArrivalSeconds = Uncorrected;
    Node.CorrectionErrorKm = (real32)Error;
    Node.CheckedMidcourse = true;
    State->WaitForWarpRelease = true;
}
