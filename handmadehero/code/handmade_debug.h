#pragma once

#include "handmade_camera.h"
#include "handmade_font.h"
#include "handmade_orbit.h"
#include "handmade_system_config.h"
#include <stdio.h>
#include <string.h>

constexpr int DebugPanelInset = 336;
constexpr int DebugFlightPanelsBottom = 620;
constexpr int DebugGravityBottom = DebugFlightPanelsBottom + 172;
constexpr int DebugInstrumentsBottom = 508;
constexpr int DebugTransferBottom = 706;
constexpr uint32 DebugNodeColor = 0xFF86CD;
constexpr int DebugNodeTop = DebugTransferBottom + 8;
constexpr int DebugNodeBottom = 990;
constexpr int DebugBudgetBottom = 1066;

// Debug-only history occupies the beginning of transient storage, outside replay snapshots.
struct debug_conservation
{
    bool Valid, Surface, Restart;
    v2 LastPosition, LastVelocity;
    orbital_invariants Reference, Current;
    real64 PeakEnergy, PeakH;
    int TimeScale, Steps;
    real64 EngineAccelMS2; // positive toward the nose, negative toward the tail
};

inline debug_conservation *
DebugConservationStorage(const game_memory *Memory)
{
    if(Memory->TransientStorageSize < sizeof(debug_conservation)) return nullptr;
    return (debug_conservation *)Memory->TransientStorage;
}

inline bool
DebugMatchesShip(const debug_conservation &Stats, const spacecraft &Ship)
{
    return Stats.Valid && Stats.LastPosition.X == Ship.Position.X &&
           Stats.LastPosition.Y == Ship.Position.Y && Stats.LastVelocity.X == Ship.Velocity.X &&
           Stats.LastVelocity.Y == Ship.Velocity.Y;
}

inline void
DebugBeginCoast(debug_conservation *Stats, const spacecraft &Ship, const celestial_body &Body)
{
    // A replay rewind may restore a different ship between updates.
    if(!DebugMatchesShip(*Stats, Ship))
    {
        *Stats = {};
        Stats->Reference = MeasureInvariants(Ship.Position - Body.Position, Ship.Velocity - Body.Velocity, Body.Mu);
    }
}

inline void
DebugTrackCoast(debug_conservation *Stats, const spacecraft &Ship, const celestial_body &Body, bool Restart)
{
    Stats->Valid = true;
    Stats->LastPosition = Ship.Position;
    Stats->LastVelocity = Ship.Velocity;
    Stats->Current = MeasureInvariants(Ship.Position - Body.Position, Ship.Velocity - Body.Velocity, Body.Mu);
    Stats->Surface = OnBodySurface(Body, Ship.Position);
    Stats->Restart = Restart;
    if(Restart || Stats->Surface)
    {
        Stats->Reference = Stats->Current;
        Stats->PeakEnergy = Stats->PeakH = 0;
    }
    // Absolute differences remain meaningful at escape energy and on radial paths.
    Stats->PeakEnergy = fmax(Stats->PeakEnergy, fabs(Stats->Current.Energy - Stats->Reference.Energy));
    Stats->PeakH = fmax(Stats->PeakH, fabs(Stats->Current.H - Stats->Reference.H));
}

inline void
DebugDrawConservation(game_offscreen_buffer *Buffer, const debug_conservation &Stats)
{
    const char *Status = Stats.Surface ? "SURFACE" : Stats.EngineAccelMS2 != 0 ? "BURN" :
                         Stats.Restart ? "RESET" : "COAST";
    uint32 Accent = Stats.Surface || Stats.Restart ? 0xFFA565 : 0x4EDCA0;
    for(int Y = 380; Y < 576; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 380, 14, 336, Accent);
    // Lunar tides also change geocentric energy and angular momentum.
    DrawBitmapText(Buffer, 26, 392, "EARTH E AND H", 2, Accent);
    DrawBitmapText(Buffer, 226, 392, Status, 2, Accent);
    DrawSpan(Buffer, 414, 26, 324, 0x284359);
    DrawBitmapText(Buffer, 26, 424, "KINETIC\nPOTENTIAL\nENERGY\nANG MOM\nDELTA E\nPEAK E\nDELTA H\nPEAK H", 2, 0x85ABC7);
    orbital_invariants Now = Stats.Current;
    char Values[256];
    sprintf_s(Values, "%+14.6E\n%+14.6E\n%+14.6E\n%+14.6E",
              Now.Kinetic, Now.Potential, Now.Energy, Now.H);
    DrawBitmapText(Buffer, 154, 424, Values, 2, 0xEDF6FF);
    if(Stats.Surface || Stats.Restart)
        sprintf_s(Values, "            --\n            --\n            --\n            --");
    else
        sprintf_s(Values, "%+14.6E\n%14.6E\n%+14.6E\n%14.6E",
                  Now.Energy - Stats.Reference.Energy, Stats.PeakEnergy,
                  Now.H - Stats.Reference.H, Stats.PeakH);
    DrawBitmapText(Buffer, 154, 496, Values, 2, Accent);
    for(int Y = 584; Y < DebugFlightPanelsBottom; ++Y)
        DrawSpan(Buffer, Y, 14, DebugPanelInset, 0x091522);
    sprintf_s(Values, "WARP %6dX  STEPS %3d", Stats.TimeScale, Stats.Steps);
    DrawBitmapText(Buffer, 26, 595, Values, 2, 0x58E5F5);
}

inline void
DebugDrawThrustArrow(game_offscreen_buffer *Buffer, v2 Center, v2 WorldDirection)
{
    // Extend past the 36 px velocity line so both are visible when aligned.
    constexpr uint32 Color = 0xFFA565;
    v2 D = {WorldDirection.X, -WorldDirection.Y};
    v2 Side = {-D.Y, D.X};
    v2 Base = Center + D * 44;
    DrawLine(Buffer, Center + D * 12, Base, Color);
    DrawFilledTriangle(Buffer, Center + D * 53, Base + Side * 4, Base - Side * 4, Color);
}

struct debug_engine_readout
{
    real64 MassKg, AccelMS2;
    real64 FuelKg, CapacityKg, FullFlowKgS, DeltaVMS;
};

inline void
DebugInstrumentPanel(game_offscreen_buffer *Buffer, int X, int Top, int Bottom,
                     const char *Title, uint32 Accent)
{
    for(int Y = Top; Y < Bottom; ++Y)
        DrawSpan(Buffer, Y, X, X + 322, 0x091522);
    DrawSpan(Buffer, Top, X, X + 322, Accent);
    DrawBitmapText(Buffer, X + 12, Top + 12, Title, 2, Accent);
    DrawSpan(Buffer, Top + 34, X + 12, X + 310, 0x284359);
}

inline void
DebugDrawTransfer(game_offscreen_buffer *Buffer, int X, const hohmann_transfer &Plan,
                  real64 StartKm, real64 TargetKm, const maneuver_node &Node)
{
    uint32 Gold = 0xFFD36A;
    DebugInstrumentPanel(Buffer, X, 516, DebugTransferBottom, "HOHMANN", Gold);
    char Text[192];
    sprintf_s(Text, "ALT %.0f KM", TargetKm);
    DrawBitmapText(Buffer, X + 310 - (int)strlen(Text) * 12, 528, Text, 2, Gold);
    if(Node.IsHohmann() && Node.Pilot == pilot_mode::Complete && Node.Seconds + Node.ArrivalSeconds > 0)
    {
        sprintf_s(Text, "CURRENT ALT %8.1f KM\nARRIVAL IN %9.1f S", StartKm, Node.Seconds + Node.ArrivalSeconds);
        DrawBitmapText(Buffer, X + 12, 560, Text, 2, Gold);
        DrawBitmapText(Buffer, X + 12, 610, Node.Cruising ? "AUTO COAST TO TARGET" : "U PLAN CIRCULARIZATION", 2, 0xEDF6FF);
        return;
    }
    if(!Plan.Feasible)
    {
        DrawBitmapText(Buffer, X + 12, 560, "CHECK FUEL / THRUST", 2, 0xFF664B);
        return;
    }
    sprintf_s(Text, "B1 %7.2f M/S %6.2f S\nB2 %7.2f M/S %6.2f S",
              Plan.DepartureMS, Plan.FirstSeconds, Plan.ArrivalMS, Plan.SecondSeconds);
    DrawBitmapText(Buffer, X + 12, 560, Text, 2, 0xEDF6FF);
    DrawBitmapText(Buffer, X + 12, 600, "TOTAL DV\nFUEL REQ\nTRANSFER", 2, 0x85ABC7);
    sprintf_s(Text, "%10.2f M/S\n%10.2f KG\n%10.2f S",
              fabs(Plan.DepartureMS) + fabs(Plan.ArrivalMS),
              Plan.FirstFuelKg + Plan.SecondFuelKg, Plan.TransferSeconds);
    DrawBitmapText(Buffer, X + 114, 600, Text, 2, 0xEDF6FF);
    DrawSpan(Buffer, 656, X + 12, X + 310, 0x284359);
    DrawBitmapText(Buffer, X + 12, 664, "[ ] ALT KM  CTRL COARSE\nSHIFT FINE  CTRL+SHIFT 1", 2, Gold);
}

inline void
DebugDrawEngine(game_offscreen_buffer *Buffer, int X, const debug_engine_readout &Info)
{
    bool Empty = Info.FuelKg <= 0;
    const char *Mode = Empty ? "EMPTY" : Info.AccelMS2 > 0 ? "FORWARD" :
                       Info.AccelMS2 < 0 ? "REVERSE" : "IDLE";
    uint32 Accent = Empty ? 0xFF664B : Info.AccelMS2 > 0 ? 0x4EDCA0 :
                    Info.AccelMS2 < 0 ? 0xFFA565 : 0x85ABC7;
    DebugInstrumentPanel(Buffer, X, 14, 136, "ENGINE", Accent);
    int ModeX = X + 310 - 12 * (int)strlen(Mode);
    DrawFilledCircle(Buffer, {(real64)ModeX - 13, 33}, 4, Accent);
    DrawBitmapText(Buffer, ModeX, 26, Mode, 2, Accent);
    DrawBitmapText(Buffer, X + 12, 58, "MASS\nTHRUST\nACCEL\nFLOW", 2, 0x85ABC7);
    char Values[128];
    sprintf_s(Values, "%10.2f KG\n%10.2f KN\n%10.2f M/S^2\n%10.2f KG/S",
              Info.MassKg, fabs(Info.AccelMS2) * Info.MassKg * 0.001, fabs(Info.AccelMS2),
              Info.AccelMS2 != 0 ? Info.FullFlowKgS : 0.0);
    DrawBitmapText(Buffer, X + 114, 58, Values, 2, 0xEDF6FF);
}

inline void
DebugDrawFuel(game_offscreen_buffer *Buffer, int X, const debug_engine_readout &Info)
{
    real64 Ratio = Info.CapacityKg > 0 ? fmin(1.0, fmax(0.0, Info.FuelKg / Info.CapacityKg)) : 0;
    uint32 Accent = Ratio <= 0.10 ? 0xFF664B : Ratio <= 0.20 ? 0xFFA565 : 0x4EDCA0;
    DebugInstrumentPanel(Buffer, X, 144, 284, "FUEL", Accent);
    char Text[64];
    if(Ratio > 0 && Ratio < 0.001) sprintf_s(Text, " <0.1%%");
    else sprintf_s(Text, "%5.1f%%", Ratio * 100);
    DrawBitmapText(Buffer, X + 238, 156, Text, 2, Accent);
    // Each block is 5% of the tank. Fill the last block to pixel precision.
    for(int I = 0; I < 20; ++I)
    {
        int Left = X + 12 + I * 15;
        int Filled = (int)round(13.0 * fmax(0.0, fmin(1.0, Ratio * 20 - I)));
        if(I == 0 && Ratio > 0 && Filled == 0) Filled = 1;
        for(int Y = 189; Y < 203; ++Y)
        {
            DrawSpan(Buffer, Y, Left, Left + 13, 0x233D53);
            DrawSpan(Buffer, Y, Left, Left + Filled, Accent);
        }
    }
    DrawBitmapText(Buffer, X + 12, 214, "REMAIN\nBURN TIME", 2, 0x85ABC7);
    if(Info.FuelKg > 0 && Info.FuelKg < 0.01) sprintf_s(Text, "%10s KG", "<0.01");
    else sprintf_s(Text, "%10.2f KG", Info.FuelKg);
    DrawBitmapText(Buffer, X + 114, 214, Text, 2, 0xEDF6FF);
    // Endurance at full thrust is available even when the engine is idle.
    if(Info.FullFlowKgS > 0)
    {
        real64 Seconds = Info.FuelKg / Info.FullFlowKgS;
        if(Seconds > 0 && Seconds < 0.01) sprintf_s(Text, "%10s S", "<0.01");
        else sprintf_s(Text, "%10.2f S", Seconds);
    }
    else sprintf_s(Text, "%10s", "--");
    DrawBitmapText(Buffer, X + 114, 232, Text, 2, 0xEDF6FF);
    DrawSpan(Buffer, 253, X + 12, X + 310, 0x284359);
    uint32 DeltaColor = Info.FuelKg > 0 ? 0x58E5F5 : 0xFF664B;
    DrawBitmapText(Buffer, X + 12, 261, "DELTA-V", 2, DeltaColor);
    sprintf_s(Text, "%10.2f M/S", Info.DeltaVMS);
    DrawBitmapText(Buffer, X + 114, 261, Text, 2, DeltaColor);
}

// Match ship rotation: zero is world +Y and positive angles turn left.
inline real64
DebugDirectionDegrees(v2 Direction)
{
    return atan2(-Direction.X, Direction.Y) * (180.0 / Pi64);
}

inline void
DebugDrawNodeMarker(game_offscreen_buffer *Buffer, v2 P, const maneuver_preview &Plan)
{
    v2 Right = {9, 0}, Up = {0, -9};
    DrawLine(Buffer, P + Up, P + Right, DebugNodeColor);
    DrawLine(Buffer, P + Right, P - Up, DebugNodeColor);
    DrawLine(Buffer, P - Up, P - Right, DebugNodeColor);
    DrawLine(Buffer, P - Right, P + Up, DebugNodeColor);
    if(Plan.FuelKg == 0) return;
    v2 D = {Plan.Direction.X, -Plan.Direction.Y};
    v2 Side = {-D.Y, D.X};
    v2 Base = P + D * 37;
    DrawLine(Buffer, P, Base, DebugNodeColor);
    DrawFilledTriangle(Buffer, Base + D * 10, Base + Side * 5, Base - Side * 5, DebugNodeColor);
}

inline void
DebugDrawManeuver(game_offscreen_buffer *Buffer, int X, const maneuver_node &Node,
                  const maneuver_preview &Plan, real64 TargetKm, const char *ReferenceName)
{
    if(!Node.Visible())
    {
        if(Buffer->Height >= DebugNodeTop + 36)
            DebugInstrumentPanel(Buffer, X, DebugNodeTop, DebugNodeTop + 36,
                                 "U HOHMANN  T/M TRANSFER", DebugNodeColor);
        return;
    }
    char Title[24];
    sprintf_s(Title, "%.8s NODE", ReferenceName);
    DebugInstrumentPanel(Buffer, X, DebugNodeTop, DebugNodeBottom, Title, DebugNodeColor);
    bool Passed = Node.Seconds <= 0;
    bool AutoDV = Node.DeltaVMode != delta_v_mode::Manual;
    bool Transfer = Node.IsTransfer();
    bool Capture = Node.DeltaVMode == delta_v_mode::Capture;
    if(Capture && Node.Pilot == pilot_mode::Blocked)
    {
        DrawBitmapText(Buffer, X + 12, 760, "NO SAFE CAPTURE\nCHECK APPROACH AND FUEL\nM CLEAR", 2, 0xFFA565);
        return;
    }
    if(Node.IsHohmann() && Node.Pilot == pilot_mode::Blocked)
    {
        DrawBitmapText(Buffer, X + 12, 760, "CHECK ORBIT AND FUEL\nRESERVE BOTH BURNS\nM CLEAR", 2, 0xFFA565);
        return;
    }
    if(Transfer && Node.Pilot == pilot_mode::Blocked)
    {
        DrawBitmapText(Buffer, X + 12, 760, "NO SAFE TRANSFER\nUSE NEAR-CIRCULAR ORBIT\nCHECK FUEL AND RETRY\nM CLEAR", 2, 0xFFA565);
        return;
    }
    bool Unavailable = Node.DeltaVMode == delta_v_mode::Unavailable;
    const char *Status = !Plan.Valid ? "OUT OF RANGE" :
                         Unavailable ? "NO SOLUTION" :
                         AutoDV && Node.DeltaVMS == 0 ? "ON TARGET" :
                         !Plan.Feasible ? (Plan.BurnSeconds > 0 ? "LOW FUEL" : "NO THRUST") :
                         Plan.Impact ? "IMPACT" : Passed ? "PASSED" : Node.Held ? "PLAN HELD" :
                         Node.DeltaVMode == delta_v_mode::Circularize ? "CIRCULARIZE" :
                         Capture ? "CAPTURE" : Transfer ? "TRANSFER" : AutoDV ? "AUTO DV" :
                         !Plan.Orbit.Bound ? "ESCAPE" : "PREVIEW";
    uint32 StatusColor = !Plan.Valid || !Plan.Feasible || Plan.Impact || Unavailable ? 0xFF664B : DebugNodeColor;
    switch(Node.Pilot)
    {
        case pilot_mode::Turning:   Status = "AUTO TURN"; break;
        case pilot_mode::Waiting:   Status = "AUTO COAST"; break;
        case pilot_mode::Burning:   Status = "AUTO BURN"; break;
        case pilot_mode::Complete:  Status = Node.Cruising ? "AUTO COAST" : "AUTO DONE"; StatusColor = 0x4EDCA0; break;
        case pilot_mode::Cancelled: Status = "CANCELLED"; StatusColor = 0xFFA565; break;
        case pilot_mode::TooLate:   Status = "TOO LATE"; StatusColor = 0xFF664B; break;
        case pilot_mode::Blocked:
        {
            if(!AutoDV && Node.DeltaVMS == 0) Status = "ZERO DV";
            else if(Plan.Valid && Plan.Feasible && Node.DeltaVMS != 0 && !Plan.Impact) Status = "NO THRUST";
            StatusColor = 0xFF664B;
        } break;
        case pilot_mode::Manual: break;
    }
    DrawBitmapText(Buffer, X + 310 - 12 * (int)strlen(Status), 726, Status, 2, StatusColor);
    constexpr uint32 Label = 0x85ABC7, White = 0xEDF6FF;
    char Text[160];
    DrawBitmapText(Buffer, X + 12, 758, Passed ? "NODE AGO" : "NODE IN", 2, Label);
    DrawBitmapText(Buffer, X + 12, 776, "DELTA-V", 2, Label);
    if(Unavailable) sprintf_s(Text, "%10.2f S\n        --", fabs(Node.Seconds));
    else sprintf_s(Text, "%10.2f S\n%+10.2f M/S", fabs(Node.Seconds), Node.DeltaVMS);
    DrawBitmapText(Buffer, X + 114, 758, Text, 2, DebugNodeColor);
    if(Unavailable && Plan.Valid)
        DrawBitmapText(Buffer, X + 12, 812, "NO ALONG-TRACK SOLUTION\nMOVE NODE OR SET DV", 2, StatusColor);
    else if(Plan.Valid)
    {
        DrawBitmapText(Buffer, X + 12, 794, "HEADING\nFUEL REQ\nBURN", 2, Label);
        sprintf_s(Text, "%+10.1f DEG\n%10.2f KG", DebugDirectionDegrees(Plan.Direction), Plan.FuelKg);
        DrawBitmapText(Buffer, X + 114, 794, Text, 2, White);
        if(Plan.Feasible && Node.DeltaVMS != 0)
        {
            real64 Start = Node.Seconds - 0.5 * Plan.BurnSeconds;
            bool Started = Node.FiredSeconds > 0;
            const char *Timer = Started ? "BURN REM" : Start < 0 ? "LATE BY" : "START IN";
            real64 Seconds = Started ? fmax(0.0, Plan.BurnSeconds - Node.FiredSeconds) : fabs(Start);
            DrawBitmapText(Buffer, X + 12, 848, Timer, 2, Label);
            sprintf_s(Text, "%10.2f S\n%10.2f S", Plan.BurnSeconds, Seconds);
            DrawBitmapText(Buffer, X + 114, 830, Text, 2, Started || Start <= 0 ? 0xFFA565 : White);
        }
        else DrawBitmapText(Buffer, X + 114, 830, "        --\n        --", 2, Label);
        DrawSpan(Buffer, 870, X + 12, X + 310, 0x284359);
        DrawBitmapText(Buffer, X + 12, 880, "NEW PE R\nNEW AP R", 2, Label);
        sprintf_s(Text, "%10.1f KM", Plan.Orbit.PeriapsisKm);
        DrawBitmapText(Buffer, X + 114, 880, Text, 2, Plan.Impact ? 0xFF664B : White);
        if(Plan.Orbit.ApoapsisKm > 0 && Plan.Orbit.ApoapsisKm < 1.e8)
            sprintf_s(Text, "%10.1f KM", Plan.Orbit.ApoapsisKm);
        else sprintf_s(Text, "%10s", !Plan.Orbit.Bound ? "OPEN" :
                       Plan.Orbit.ApoapsisKm > 0 ? ">= 1E8 KM" : "--");
        DrawBitmapText(Buffer, X + 114, 898, Text, 2, White);
    }
    else DrawBitmapText(Buffer, X + 12, 812, "NO COAST TO NODE\nMOVE CLOSER ON PATH", 2, StatusColor);
    DrawSpan(Buffer, 920, X + 12, X + 310, 0x284359);
    if(Node.IsHohmann() && Node.Cruising)
        DrawBitmapText(Buffer, X + 12, 930, "COAST TO TARGET\n1X AT ETA - 2 MIN\nENTER STOP AUTO COAST", 2, Label);
    else if(Node.IsHohmann() && Node.Pilot == pilot_mode::Complete && Node.ArrivalSeconds + Node.Seconds > 0)
        DrawBitmapText(Buffer, X + 12, 930, "U PLAN CIRCULARIZATION", 2, Label);
    else if(Node.Cruising)
        DrawBitmapText(Buffer, X + 12, 930, "DEPARTURE COMPLETE\n1X AT ETA - 5 MIN\nENTER STOP AUTO COAST", 2, Label);
    else if(Transfer && Node.Pilot == pilot_mode::Complete)
        DrawBitmapText(Buffer, X + 12, 930, "DEPARTURE COMPLETE\nM CAPTURE NEAR TARGET", 2, Label);
    else if(Node.Pilot == pilot_mode::Complete)
    {
        sprintf_s(Text, "PE ERR  %+10.3f KM", Node.PeErrorKm);
        DrawBitmapText(Buffer, X + 12, 930, Text, 2, White);
        if(Node.HasApError) sprintf_s(Text, "AP ERR  %+10.3f KM", Node.ApErrorKm);
        else sprintf_s(Text, "AP ERR          --");
        DrawBitmapText(Buffer, X + 12, 948, Text, 2, White);
        DrawBitmapText(Buffer, X + 12, 966, "M CLEAR    RMB REPLAN", 2, Label);
    }
    else if(Node.Automatic())
    {
        sprintf_s(Text, "FIRED   %10.2f S\nENTER CANCEL", Node.FiredSeconds);
        DrawBitmapText(Buffer, X + 12, 930, Text, 2, White);
        DrawBitmapText(Buffer, X + 12, 966, Plan.Impact ? "IMPACT ON PLANNED PATH" : "W/S OR TURN TO OVERRIDE",
                       2, Plan.Impact ? 0xFF664B : Label);
    }
    else if(Node.Held)
    {
        sprintf_s(Text, "FIRED   %10.2f S\nM CLEAR    RMB REPLAN\nMANUAL THRUST ONLY", Node.FiredSeconds);
        DrawBitmapText(Buffer, X + 12, 930, Text, 2, Label);
    }
    else if(Node.DeltaVMode == delta_v_mode::Correction)
    {
        sprintf_s(Text, "MIDCOURSE ERR %+.2f KM\nDV %+.5f M/S\nENTER CORRECT   M SKIP",
                  Node.CorrectionErrorKm, Node.DeltaVMS);
        DrawBitmapText(Buffer, X + 12, 930, Text, 2, Label);
    }
    else if(Node.DeltaVMode == delta_v_mode::Arrival)
        DrawBitmapText(Buffer, X + 12, 930, "CIRCULARIZE\nENTER CONFIRM   M CLEAR", 2, Label);
    else if(Capture)
        DrawBitmapText(Buffer, X + 12, 930, "ORBIT CAPTURE\nEDITS SWITCH TO MANUAL\nENTER CONFIRM   M CLEAR", 2, Label);
    else if(Transfer)
        DrawBitmapText(Buffer, X + 12, 930, "TRANSFER\nEDITS SWITCH TO MANUAL\nENTER CONFIRM   M CLEAR", 2, Label);
    else if(AutoDV)
    {
        sprintf_s(Text, "ALTITUDE %8.0f KM\nJ/L TIME   I/K MANUAL\nENTER CONFIRM   M CLEAR", TargetKm);
        DrawBitmapText(Buffer, X + 12, 930, Text, 2, Label);
    }
    else DrawBitmapText(Buffer, X + 12, 930, "J/L TIME    K/I DELTA-V\nSHIFT FINE  M REMOVE\nENTER AUTO  RMB MOVE", 2, Label);
}

inline bool
DebugShowBudget(const maneuver_node &Node, int Height)
{
    return Height >= DebugBudgetBottom && Node.IsTransfer() && Node.Visible() &&
           Node.Original.Valid && Node.Original.Feasible && Node.FiredSeconds == 0 &&
           Node.Seconds >= 0.5 * Node.Original.BurnSeconds &&
           ((Node.Pilot == pilot_mode::Manual && !Node.Held) || Node.Automatic());
}

inline void
DebugDrawBudget(game_offscreen_buffer *Buffer, int X, real64 BurnMS, real64 CaptureMS, real64 AvailableMS)
{
    int Top = DebugNodeBottom + 8;
    for(int Y = Top; Y < DebugBudgetBottom; ++Y)
        DrawSpan(Buffer, Y, X, X + 322, 0x091522);
    DrawSpan(Buffer, Top, X, X + 322, DebugNodeColor);
    if(CaptureMS < 0)
    {
        DrawBitmapText(Buffer, X + 12, Top + 10, "LEG DV UNAVAILABLE\nCHECK ARRIVAL PATH", 2, 0xFFA565);
        return;
    }
    real64 Total = fabs(BurnMS) + CaptureMS;
    real64 Reserve = AvailableMS - Total;
    char Text[96];
    DrawBitmapText(Buffer, X + 12, Top + 8, "CAP EST\nLEG DV\nRESERVE", 2, 0x85ABC7);
    sprintf_s(Text, "%10.2f M/S\n%10.2f M/S", CaptureMS, Total);
    DrawBitmapText(Buffer, X + 114, Top + 8, Text, 2, 0xEDF6FF);
    sprintf_s(Text, "%+10.2f M/S", Reserve);
    DrawBitmapText(Buffer, X + 114, Top + 44, Text, 2, Reserve >= 0 ? 0x4EDCA0 : 0xFF664B);
}

inline void
DebugDrawDirection(game_offscreen_buffer *Buffer, int X, v2 Nose, v2 Motion, v2 Thrust)
{
    DebugInstrumentPanel(Buffer, X, 292, DebugInstrumentsBottom, "DIRECTION", 0x58E5F5);
    DrawBitmapText(Buffer, X + 226, 304, "0 = +Y", 2, 0x85ABC7);
    v2 Center = {X + 89.0, 417};
    DrawFilledCircle(Buffer, Center, 71, 0x050B16);
    DrawCircle(Buffer, Center, 71, 0x365271);
    for(int I = 0; I < 36; ++I)
    {
        v2 Axis = Rotate({0, 1}, I * Pi64 / 18);
        bool Major = I % 9 == 0;
        DrawLine(Buffer, Center + Axis * (Major ? 57 : 64), Center + Axis * 69,
                 Major ? 0x85ABC7 : 0x365271);
    }
    constexpr uint32 White = 0xEDF6FF, Mint = 0x4EDCA0, Orange = 0xFFA565;
    if(Dot(Thrust, Thrust) > 0) DebugDrawThrustArrow(Buffer, Center, Thrust);
    if(Dot(Motion, Motion) > 0)
    {
        v2 D = {Motion.X, -Motion.Y};
        DrawLine(Buffer, Center, Center + D * 31, Mint);
        DrawCircle(Buffer, Center + D * 35, 4, Mint);
    }
    v2 Forward = {Nose.X, -Nose.Y};
    v2 Side = {-Forward.Y, Forward.X};
    v2 Base = Center - Forward * 8;
    DrawFilledTriangle(Buffer, Center + Forward * 12, Base + Side * 8, Base - Side * 8, White);

    auto Readout = [&](int Y, const char *Name, v2 D, uint32 Color)
    {
        char Angle[32];
        if(Dot(D, D) > 0)
        {
            real64 Degrees = DebugDirectionDegrees(D);
            sprintf_s(Angle, "%+6.1f DEG", fabs(Degrees) < 0.05 ? 0.0 : Degrees);
        }
        else sprintf_s(Angle, "--");
        DrawBitmapText(Buffer, X + 182, Y, Name, 2, Color);
        DrawBitmapText(Buffer, X + 182, Y + 19, Angle, 2, 0xEDF6FF);
    };
    Readout(345, "NOSE", Nose, White);
    Readout(400, "VELOCITY", Motion, Mint);
    Readout(455, "THRUST", Thrust, Orange);
}

// Choose 1, 2 or 5 times a power of ten, keeping minor lines at least 20 px apart.
inline int
DebugGridStepKm(camera_2d Camera)
{
    real64 MinimumKm = 20.0 / Camera.PixelsPerKm;
    int Step = 1;
    while(10.0 * Step <= MinimumKm) Step *= 10;
    if(Step >= MinimumKm) return Step;
    if(2 * Step >= MinimumKm) return 2 * Step;
    if(5 * Step >= MinimumKm) return 5 * Step;
    return 10 * Step;
}

inline void
DebugDrawWorldGrid(game_offscreen_buffer *Buffer, camera_2d Camera)
{
    real64 StepKm = DebugGridStepKm(Camera);
    v2 TopLeft = ScreenToWorld(Camera, {0, 0});
    v2 BottomRight = ScreenToWorld(Camera, {(real64)Buffer->Width, (real64)Buffer->Height});

    // Index from world zero, but visit only lines inside the camera.
    int64 FirstX = (int64)ceil(TopLeft.X / StepKm);
    int64 LastX = (int64)floor(BottomRight.X / StepKm);
    int64 FirstY = (int64)ceil(BottomRight.Y / StepKm);
    int64 LastY = (int64)floor(TopLeft.Y / StepKm);
    constexpr uint32 Minor = 0x112032;
    constexpr uint32 Major = 0x203950;
    for(int64 I = FirstX; I <= LastX; ++I)
    {
        real64 X = WorldToScreen(Camera, {(real64)I * StepKm, 0}).X;
        uint32 Color = (I == 0) ? 0x377F79 : (I % 5 == 0 ? Major : Minor);
        DrawLine(Buffer, {X, 0}, {X, Buffer->Height - 1.0}, Color);
    }
    for(int64 I = FirstY; I <= LastY; ++I)
    {
        real64 Y = round(WorldToScreen(Camera, {0, (real64)I * StepKm}).Y);
        uint32 Color = (I == 0) ? 0x925449 : (I % 5 == 0 ? Major : Minor);
        DrawSpan(Buffer, (int)Y, 0, Buffer->Width, Color);
    }
}

inline void
DebugScaleLabel(char (&Label)[24], real64 DistanceKm)
{
    if(DistanceKm >= AU) sprintf_s(Label, "%.2f AU", DistanceKm / AU);
    else if(DistanceKm >= LD) sprintf_s(Label, "%.2f LD", DistanceKm / LD);
    else sprintf_s(Label, "%.0f KM", DistanceKm);
}

inline void
DebugDrawScaleBar(game_offscreen_buffer *Buffer, camera_2d Camera)
{
    int StepKm = DebugGridStepKm(Camera);
    real64 StepPx = StepKm * Camera.PixelsPerKm;
    int Y = Buffer->Height - 18;
    int X = 16;
    constexpr uint32 Color = 0xA9C9E0;
    // The full bar spans five minor cells, exactly one major interval.
    DrawSpan(Buffer, Y, X, X + round(5 * StepPx) + 1, Color);
    for(int I = 0; I <= 5; ++I)
    {
        real64 Tick = X + round(I * StepPx);
        real64 Height = (I == 0 || I == 5) ? 8.0 : 4.0;
        DrawLine(Buffer, {Tick, Y - Height}, {Tick, (real64)Y}, Color);
    }

    char Label[24];
    DebugScaleLabel(Label, 5.0 * StepKm);
    DrawBitmapText(Buffer, X, Y - 27, Label, 2, Color);
}

inline void
DebugDrawGravity(game_offscreen_buffer *Buffer, const celestial_body &Primary,
                 gravity_sources Sources, v2 Position, real64 CoastSeconds, real64 PlannedSeconds, const char *Dominant)
{
    if(Buffer->Height < DebugGravityBottom + 50) return;
    int X = 14, Y = DebugFlightPanelsBottom + 8;
    DebugInstrumentPanel(Buffer, X, Y, DebugGravityBottom, "GRAVITY M/S^2", 0x58E5F5);
    v2 Direct = GravityAt(Primary, Position);
    v2 Tide = Sources.Tide(Primary.Position, Position);
    DrawBitmapText(Buffer, X + 12, Y + 44, "PRIMARY\nTIDES\nNET", 2, 0x85ABC7);
    char Values[128];
    sprintf_s(Values, "%14.6E\n%14.6E\n%14.6E",
              1000 * Length(Direct), 1000 * Length(Tide), 1000 * Length(Direct + Tide));
    DrawBitmapText(Buffer, X + 140, Y + 44, Values, 2, 0xEDF6FF);
    sprintf_s(Values, "DOMINANT %.15s", Dominant);
    DrawBitmapText(Buffer, X + 12, Y + 102, Values, 2, 0x58E5F5);
    auto Duration = [&](int Row, const char *Label, real64 Seconds, uint32 Color)
    {
        int T = (int)Seconds;
        if(T > 0) sprintf_s(Values, "%-10s %2dD %02d:%02d:%02d", Label, T / 86400,
                           T / 3600 % 24, T / 60 % 60, T % 60);
        else sprintf_s(Values, "%-10s           --", Label);
        DrawBitmapText(Buffer, X + 12, Y + Row, Values, 2, Color);
    };
    Duration(122, "COAST", CoastSeconds, 0x58E5F5);
    Duration(140, "AFTER BURN", PlannedSeconds, DebugNodeColor);
}

inline void
DebugDrawSatelliteOrbit(game_offscreen_buffer *Buffer, const celestial_body &Satellite,
                    const celestial_body &Parent, const body_orbit &Orbit, real64 Seconds)
{
    int X = 14, Y = DebugGravityBottom + 8;
    if(Buffer->Height < Y + 198 + 50) return;
    char Text[256];
    sprintf_s(Text, "%.8s", Satellite.Name);
    DebugInstrumentPanel(Buffer, X, Y, Y + 198, Text, Satellite.Color);
    sprintf_s(Text, "PERIOD %.4f D", Orbit.PeriodSeconds / 86400);
    DrawBitmapText(Buffer, X + 310 - 12 * (int)strlen(Text), Y + 12, Text, 2, 0xA9C9E0);
    v2 R = Satellite.Position - Parent.Position, V = Satellite.Velocity - Parent.Velocity;
    int Clock = (int)fmod(Seconds, 86400);
    sprintf_s(Text, "T+ %.0fD %02d:%02d:%02d", floor(Seconds / 86400),
              Clock / 3600, Clock / 60 % 60, Clock % 60);
    DrawBitmapText(Buffer, X + 12, Y + 44, Text, 2, 0x58E5F5);
    DrawBitmapText(Buffer, X + 12, Y + 69, "RANGE\nSPEED\nPOS X\nPOS Y\nVEL X\nVEL Y", 2, 0x85ABC7);
    sprintf_s(Text, "%11.1f KM\n%11.5f KM/S\n%+11.1f KM\n%+11.1f KM\n%+11.5f KM/S\n%+11.5f KM/S",
              Length(R), Length(V), R.X, R.Y, V.X, V.Y);
    DrawBitmapText(Buffer, X + 108, Y + 69, Text, 2, 0xEDF6FF);
}

inline void
DebugDrawBodySeparation(game_offscreen_buffer *Buffer, camera_2d Camera,
                        const celestial_body &A, const celestial_body &B)
{
    v2 P = WorldToScreen(Camera, A.Position);
    v2 Q = WorldToScreen(Camera, B.Position);
    // Keep the dimension line clear of the local orbit and both instrument panels.
    auto InMap = [&](v2 Point)
    {
        return Point.X > DebugPanelInset + 36 && Point.X < Buffer->Width - DebugPanelInset - 36 &&
               Point.Y > 20 && Point.Y < Buffer->Height - 20;
    };
    if(!InMap(P) || !InMap(Q) || Length(Q - P) < 240) return;
    v2 Normal = NormalizeOrZero({Q.Y - P.Y, P.X - Q.X});
    P = P + Normal * 84;
    Q = Q + Normal * 84;
    if(!InMap(P) || !InMap(Q)) return;
    constexpr uint32 Color = 0x527795;
    DrawLine(Buffer, P, Q, Color);
    DrawLine(Buffer, P - Normal * 6, P + Normal * 6, Color);
    DrawLine(Buffer, Q - Normal * 6, Q + Normal * 6, Color);
    char Text[32];
    int Width = 12 * sprintf_s(Text, "%.0f KM", Length(B.Position - A.Position));
    int X = (int)round((P.X + Q.X) * 0.5) - Width / 2;
    int Y = (int)round((P.Y + Q.Y) * 0.5) - 7;
    for(int Row = Y - 5; Row < Y + 19; ++Row)
        DrawSpan(Buffer, Row, X - 12, X + Width + 12, 0x091522);
    DrawBitmapText(Buffer, X, Y, Text, 2, 0xA9C9E0);
}

inline void
DebugDrawFlightHUD(game_offscreen_buffer *Buffer, const spacecraft *Ship,
                   const char *CameraName, const celestial_body &Body)
{
    v2 Relative = Ship->Position - Body.Position;
    v2 Velocity = Ship->Velocity - Body.Velocity;
    real64 RadialSpeed = Dot(Velocity, NormalizeOrZero(Relative));
    real64 GravityKmPerSecondSquared = Length(GravityAt(Body, Ship->Position));

    // Screen-space overlay. Keep the readout anchored while the world moves.
    constexpr uint32 Mint = 0x4EDCA0;
    for(int Y = 14; Y < 204; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 14, 14, 336, Mint);
    DrawBitmapText(Buffer, 26, 26, "FLIGHT", 2, Mint);
    DrawBitmapText(Buffer, 178, 26, "CAM", 2, 0x7FA5C2);
    DrawBitmapText(Buffer, 226, 26, CameraName, 2, 0xEDF6FF);
    DrawSpan(Buffer, 48, 26, 324, 0x284359);

    DrawBitmapText(Buffer, 26, 58,
                   "POS X\nPOS Y\nRADIUS\nSPEED\nRADIAL\nGRAVITY\nROTATION\nTURN", 2, 0x85ABC7);
    char Values[384];
    sprintf_s(Values, "%+10.2f KM\n%+10.2f KM\n%10.2f KM\n%10.3f KM/S\n"
                      "%+10.3f KM/S\n%10.3f M/S^2\n%+10.1f DEG\n%+10.1f DEG/S",
              Relative.X, Relative.Y, Length(Relative),
              Length(Velocity), RadialSpeed, GravityKmPerSecondSquared * 1000.0,
              Ship->Rotation * 180.0 / Pi64, Ship->AngularVelocity * 180.0 / Pi64);
    DrawBitmapText(Buffer, 128, 58, Values, 2, 0xEDF6FF);
}

inline void
DebugDrawOrbitHUD(game_offscreen_buffer *Buffer, const spacecraft &Ship, const celestial_body &Body, const char *Title)
{
    orbit_info Orbit = MeasureOrbit(Body, Ship);
    bool Surface = OnBodySurface(Body, Ship.Position);
    bool Impact = Orbit.PeriapsisKm <= Body.RadiusKm &&
                  (Orbit.Bound || Dot(Ship.Position - Body.Position, Ship.Velocity - Body.Velocity) < 0);
    const char *Status = Surface ? "SURFACE" : Impact ? "IMPACT" :
                         !Orbit.Bound ? "ESCAPE" :
                         Orbit.Eccentricity < CircularEccentricity ? "CIRCULAR" : "ELLIPSE";
    uint32 Accent = (Surface || Impact) ? 0xFFA565 : 0x4EDCA0;
    for(int Y = 212; Y < 372; ++Y)
        DrawSpan(Buffer, Y, 14, 336, 0x091522);
    DrawSpan(Buffer, 212, 14, 336, Accent);
    DrawBitmapText(Buffer, 26, 224, Title, 2, Accent);
    DrawBitmapText(Buffer, 218, 224, Status, 2, Accent);
    DrawSpan(Buffer, 246, 26, 324, 0x284359);
    DrawBitmapText(Buffer, 26, 256, "CIRC V\nESC V\nECC\nPERI R\nAPO R\nPERIOD", 2, 0x85ABC7);

    char Values[128];
    sprintf_s(Values, "%10.5f KM/S\n%10.5f KM/S", Orbit.CircularSpeed, Orbit.EscapeSpeed);
    DrawBitmapText(Buffer, 128, 256, Values, 2, 0xEDF6FF);
    auto Row = [&](int Y, bool Available, real64 Value, const char *Unit, int Precision)
    {
        // Switch to scientific notation for very long orbits near escape.
        if(!Available) sprintf_s(Values, "%10s", "--");
        else if(Value >= 1.e7) sprintf_s(Values, "%10.2E %s", Value, Unit);
        else sprintf_s(Values, "%10.*f %s", Precision, Value, Unit);
        DrawBitmapText(Buffer, 128, Y, Values, 2, 0xEDF6FF);
    };
    bool Closed = Orbit.Bound && !Impact && !Surface;
    Row(292, !Surface, Orbit.Eccentricity, "", 6);
    Row(310, !Surface, Orbit.PeriapsisKm, "KM", 2);
    Row(328, Closed, Orbit.ApoapsisKm, "KM", 2);
    Row(346, Closed, Orbit.PeriodSeconds / 60.0, "MIN", 2);
}
