#pragma once
#include "handmade_viewport.h"
#include "handmade_terminal.h"

namespace cockpit
{
constexpr uint32 Gold=0xFFBD58, Paper=0xFFE5B1, Rust=0xFF804A, Ice=0xBEE5E9;
constexpr uint32 Steel=0x88AEBC, Rule=0x44666F;

struct desk
{
    game_offscreen_buffer *B;
    int X,Y;

    void bar(int U,int V,int W,int H,uint32 C)
    {
        for(int J=0;J<H;++J) DrawSpan(B,Y+V+J,X+U,X+U+W,C);
    }
    void text(int U,int V,const char *S,uint32 C,int Size=2,int Align=0)
    {
        U+=X-Align*3*Size*(int)strlen(S);
        DrawBitmapText(B,U+1,Y+V+2,S,Size,0x030811);
        DrawBitmapText(B,U,Y+V,S,Size,C);
    }
    void line(int U,int V,int ToX,int ToY,uint32 C)
    {
        DrawLine(B,{(double)(X+U),(double)(Y+V)},{(double)(X+ToX),(double)(Y+ToY)},C);
    }
    void shade(int U,int V,int W,int H,int Alpha)
    {
        for(int J=0;J<H;++J)
        {
            uint32 *P=PixelRow(B,Y+V+J)+X+U;
            for(int I=0;I<W;++I) P[I]=Tint(P[I],0x040D17,Alpha);
        }
    }
};
}

#include "handmade_attitude.h"

namespace cockpit
{

internal void
Systems(desk G,const game_state *State,const celestial_body &Body,real64 Accel,
        real64 Vertical,const char *Status)
{
    char S[80];
    G.text(14,12,"SHIP STATUS",Gold);
    G.text(518,12,Status,State->Crashed || State->Node.Pilot==pilot_mode::Blocked?Rust:Paper,2,2);
    G.bar(14,39,504,1,Rule);
    auto Pair=[&](int Y,const char *Label,const char *Value,uint32 Color=Paper){
        G.text(14,Y,Label,Ice); G.text(518,Y,Value,Color,2,2);
    };
    real64 Fuel=FuelRemaining(State), Level=FuelCapacityKg>0?Fuel/FuelCapacityKg:0;
    sprintf_s(S,"%.0f KG   %.1f%%",Fuel,Level*100);
    Pair(56,"FUEL",S,Level<0.1?Rust:Paper);
    for(int I=0;I<42;++I)
        G.bar(14+12*I,83,10,9,I<42*Level?(Level<0.1?Rust:Gold):Rule);
    sprintf_s(S,"%.1f M/S",RemainingDeltaVMS(Fuel)); Pair(114,"DELTA-V",S);
    sprintf_s(S,"%+.1f%%",MaxThrustN>0?100*State->ThrustN/MaxThrustN:0.0); Pair(146,"THRUST",S);
    sprintf_s(S,"%+.2f M/S^2",Accel); Pair(178,"ACCELERATION",S);
    sprintf_s(S,"%.1f KG",DryMassKg+Fuel); Pair(210,"TOTAL MASS",S);
    G.bar(14,248,504,1,Rule);
    orbit_info O=MeasureOrbit(Body,State->Ship);
    sprintf_s(S,"%.1f KM",O.PeriapsisKm-Body.RadiusKm); Pair(270,"PERIAPSIS",S);
    if(O.Bound) sprintf_s(S,"%.1f KM",O.ApoapsisKm-Body.RadiusKm);
    else sprintf_s(S,"ESCAPE");
    Pair(302,"APOAPSIS",S);
    sprintf_s(S,"%.5f",O.Eccentricity); Pair(334,"ECCENTRICITY",S);
    sprintf_s(S,"%+.1f M/S",Vertical); Pair(366,"VERTICAL SPEED",S);
    sprintf_s(S,"%+.1f DEG/S",State->Ship.AngularVelocity*180/Pi64); Pair(398,"HDG RATE",S);
}

internal void
Sight(desk G,bool Crash)
{
    for(int Side=-1;Side<=1;Side+=2)
    {
        G.line(Axis+Side*14,Eye,Axis+Side*40,Eye,Ice);
        G.line(Axis+Side*14,Eye,Axis+Side*7,Eye+7,Ice);
    }
    DrawFilledCircle(G.B,{Axis,Eye},2,Gold);
    if(Crash) G.text(Axis,Eye+50,"IMPACT  /  Z TO RESET",Rust,2,1);
}

// Orthographic view pitched 45 degrees above the orbital plane. Scale
// elliptical paths as units, keeping the marks on the corresponding paths
// even with the compressed orbital distances of a whole planetary system.
internal void
Overview(desk G,const celestial_system &System,const game_state *State)
{
    int Ref=FrameIndex(State), Root=PlanetFor(Ref);
    int Parent=SolarIndex(Root);
    const auto &Primary=System.Bodies[Root];
    auto &Ship=State->Ship;
    const auto &Local=System.Bodies[Ref];
    v2 R=Ship.Position-Local.Position;
    orbit_info O=MeasureOrbit(Local,Ship);
    real64 ShipSize=O.Bound?fmax(Length(R),O.ApoapsisKm):Length(R);
    real64 Extent=Ref==Root?ShipSize:Primary.RadiusKm;
    for(auto &L:Registry.Links)
        if(L.Parent==Parent) Extent=fmax(Extent,L.Orbit.SemiMajorKm*(1+L.Orbit.Eccentricity));
    v2 C={G.X+264.0,G.Y+197.0};
    auto Tilt=[](v2 P)->v2{return {P.X,-0.7071067811865476*P.Y};};
    auto Scale=[&](real64 A){return 218.0*cbrt(A/Extent)/A;};
    auto Path=[&](orbit_ellipse E,v2 Center,uint32 Color){
        v2 Prev=Center+Tilt(E.Point(0));
        for(int I=1;I<=128;++I)
        {
            v2 Next=Center+Tilt(E.Point(I*Pi64/64));
            DrawLine(G.B,Prev,Next,Color); Prev=Next;
        }
    };
    G.text(14,10,"ORBIT VIEW  /  45 DEG",Gold);
    G.text(518,10,Primary.Name,Ice,2,2);
    G.bar(14,36,504,1,Rule);
    v2 Anchor=C;
    for(int I=1;I<BodyCount;++I)
    {
        const auto &Link=Registry.Links[I-1];
        if(Link.Parent!=Parent) continue;
        const auto &Body=System.Bodies[FlightIndex(I)];
        body_orbit Orbit=Link.Orbit;
        real64 Factor=Scale(Orbit.SemiMajorKm*(1+Orbit.Eccentricity));
        Orbit.SemiMajorKm*=Factor;
        Path(MakeOrbitEllipse({},Orbit),C,0x426578);
        v2 P=C+Tilt(Body.Position-Primary.Position)*Factor;
        if(Body.Index==Ref) Anchor=P;
        DrawFilledCircle(G.B,P,Body.Index==Ref?6:4,Body.Color);
        bool Chosen=TransferSelected(State)?Body.Index==TargetIndex(State->Target):
                    State->LegCount && Body.Index==TargetIndex(State->Legs[0].Target);
        if(Chosen)
            DrawCircle(G.B,P,9,Gold);
        if(Chosen || Body.Index==Ref || Root==EarthIndex)
        {
            int U=(int)round(P.X)-G.X,V=(int)round(P.Y)-G.Y;
            // Place names inside the outer rim at the plot edges.
            int Align=U>385?2:U<140?0:1;
            G.text(U,V+(V<180?15:-30),Body.Name,Chosen?Gold:Ice,2,Align);
        }
    }
    DrawFilledCircle(G.B,C,10,Primary.Color);
    real64 Factor=Ref==Root?Scale(fmax(1.0,ShipSize)):26.0/fmax(1.0,ShipSize);
    if(O.Bound && O.ApoapsisKm>0 && O.Eccentricity<1)
    {
        body_orbit Orbit={0.5*(O.ApoapsisKm+O.PeriapsisKm)*Factor,O.Eccentricity,0,
                          atan2(O.PeriapsisDirection.Y,O.PeriapsisDirection.X),0};
        Path(MakeOrbitEllipse({},Orbit),Anchor,0xAC8850);
    }
    v2 Pos=Anchor+Tilt(R)*Factor;
    DrawCircle(G.B,Pos,7,Gold);
    DrawFilledCircle(G.B,Pos,3,Paper);
    G.text(14,376,"SHIP",Gold);
    G.text(518,376,"DISTANCES COMPRESSED",Steel,2,2);
}

internal void
Flight(desk G,const celestial_body &Body,real64 Speed,real64 Alt,real64 Heading,int Warp)
{
    char S[64];
    G.text(12,12,Body.Name,Gold);
    sprintf_s(S,"%dX",Warp);
    G.text(444,12,S,Warp>1?Gold:Ice,2,2);
    G.bar(12,39,432,1,Rule);
    G.text(12,59,"VEL  KM/S",Ice);
    G.text(444,59,Alt>999999?"ALT  AU":"ALT  KM",Ice,2,2);
    sprintf_s(S,"%.3f",Speed);
    G.text(12,91,S,Paper,strlen(S)>8?3:4);
    if(Alt>999999) sprintf_s(S,"%.3f",Alt/AU);
    else sprintf_s(S,"%.1f",Alt);
    G.text(444,91,S,Paper,strlen(S)>8?3:4,2);
    G.bar(12,139,432,1,Rule);
    sprintf_s(S,"HDG %03d",(int)round(Heading)%360);
    G.text(228,158,S,Gold,2,1);
    for(int I=-5;I<=5;++I)
    {
        real64 D=floor(Heading/5)*5+I*5;
        int X=228+(int)round((Heading-D)*8);
        if(X>=12 && X<=444 && abs(X-228)>56)
            G.bar(X,157,2,(int)D%10?7:15,Steel);
    }
}

internal void
Itinerary(desk G,const game_state *State,const celestial_system &System,const celestial_body &Local)
{
    const maneuver_node &Node=State->Node;
    bool Selected=TransferSelected(State);
    int Count=State->LegCount;
    int From=Local.Index;
    if(Selected) From=State->DepartureIndex;
    else if(Count) From=State->Legs[0].Origin;
    char S[96];
    G.text(14,12,"FLIGHT PLAN",Gold);
    sprintf_s(S,"%02d LEG%s",Count,Count==1?"":"S");
    G.text(518,12,S,Ice,2,2);
    G.bar(14,39,504,1,Rule);

    // Show the selected transfer separately from the confirmed legs.
    G.text(14,56,System.Bodies[From].Name,Paper,3);
    G.text(518,56,Selected?System.Bodies[TargetIndex(State->Target)].Name:Count?System.Bodies[TargetIndex(State->Legs[Count-1].Target)].Name:"--",
           Selected || Count?Paper:Steel,3,2);
    for(int X=212;X<313;X+=8) G.bar(X,66,4,2,Selected?Gold:Steel);
    G.line(314,66,306,60,Gold); G.line(314,66,306,72,Gold);

    if(Selected)
    {
        if(SolarGoal(State)) sprintf_s(S,"%.4f AU",(State->ArrivalSetting?State->ArrivalSetting:DefaultSolarRadius)*0.0001);
        else sprintf_s(S,"%.0f KM",FinalAltitudeKm(State));
        G.text(518,91,S,Ice,2,2);
    }
    const char *Phase=Node.Automatic() || Node.Cruising?"ACTIVE":
        Node.Visible() || Planner.Pending?"PREVIEW":Count&&!Selected?"PLANNED":"DEPARTURE";
    G.text(14,91,Phase,Steel);
    if(Planner.Pending) G.text(14,144,"CALCULATING TRANSFER",Gold);
    else if(Node.Visible() || Node.Cruising)
    {
        sprintf_s(S,"%+.1f M/S",Node.DeltaVMS);
        G.text(14,130,"BURN",Steel); G.text(518,130,S,Paper,2,2);
        sprintf_s(S,"T%+.1f S",-Node.Seconds);
        G.text(14,159,"NODE",Steel); G.text(518,159,S,Ice,2,2);
        if(DisplayPlan.Solved && Node.DeltaVMode==delta_v_mode::Transfer)
        {
            real64 Total=0;
            for(int I=0;I<DisplayPlan.Solved;++I) Total+=DisplayPlan.Legs[I].DeltaVMS;
            sprintf_s(S,"%.1f M/S",Total);
            G.text(14,188,DisplayPlan.Solved==DisplayPlan.Count?"TOTAL DV":"PARTIAL DV",Steel);
            G.text(518,188,S,Total>RemainingDeltaVMS(FuelRemaining(State))?Rust:Gold,2,2);
        }
    }
    else if(!Count)
    {
        G.text(14,152,Selected?"P  ADD TO PLAN":"TYPE plan TO SET A ROUTE",Gold);
    }
    else
    {
        int First=Count>3?Count-3:0;
        for(int I=First;I<Count;++I)
        {
            confirmed_leg Leg=State->Legs[I];
            int Dest=TargetIndex(Leg.Target), Y=127+29*(I-First);
            sprintf_s(S,"%02d   %s > %s",I+1,System.Bodies[Leg.Origin].Name,System.Bodies[Dest].Name);
            G.text(14,Y,S,Ice);
            if(Dest==SunIndex) sprintf_s(S,"%.4f AU",(Leg.Setting?Leg.Setting:DefaultSolarRadius)*0.0001);
            else sprintf_s(S,"%d KM",Leg.Setting?Leg.Setting:500);
            G.text(518,Y,S,Paper,2,2);
        }
    }
    G.bar(14,218,504,1,Rule);
    const char *Hint=Planner.Pending?"":Node.Automatic() || Node.Cruising?"ENTER  CANCEL":
        Node.Pilot==pilot_mode::Blocked?"BLOCKED":Node.Visible()?"ENTER  CONFIRM":
        Count==ArrayCount(State->Legs)?"PLAN FULL   SHIFT P  CLEAR":
        Count?"SHIFT P  CLEAR     M  ESTIMATE":
        Selected?"T NEXT   M ESTIMATE":"U  HOHMANN TRANSFER";
    G.text(14,234,Hint,Ice);
}

internal void
DrawTerminal(desk G,const game_state *State,const celestial_body &Local)
{
    const terminal &T=Console;
    bool Menu=T.Page!=stage::Idle && T.Page!=stage::Typing;
    int Y=Menu?536:912;
    constexpr int Width=Right-Left;
    G.shade(Left,Y,Width,Floor-Y,Menu?247:221);
    G.bar(Left,Y,Width,2,Gold); G.bar(Left,Floor-1,Width,1,Steel);
    G.bar(Left,Y,1,Floor-Y,Steel); G.bar(Right-1,Y,1,Floor-Y,Steel);
    G.text(Left+22,Y+19,"system:",Gold,3);
    G.text(Left+158,Y+19,T.Command,Paper,3);
    if(!Menu)
    {
        G.bar(Left+158+T.Length*18,Y+19,12,22,T.Page==stage::Idle?Steel:Ice);
        bool Stale=!State->LegCount && strncmp(T.Message,"plan saved",10)==0;
        G.text(Left+22,Y+64,T.Message[0]&&!Stale?T.Message:"plan   /   flight planner",Ice);
        G.text(Left+22,Y+98,T.Page==stage::Idle?"TAB  TYPE     /     ENTER  RUN":"ENTER  RUN     /     ESC  EXIT",Steel);
        return;
    }
    G.text(Right-22,Y+22,Local.Name,Ice,2,2);
    G.bar(Left+20,Y+58,Width-40,1,Rule);
    const char *Title=T.Page==stage::Mode?"CHOOSE ROUTE":T.Page==stage::Next?"NEXT STOP":
                      T.Page==stage::Review?"REVIEW ROUTE":T.PickingStop?"SELECT STOPOVER":"SELECT DESTINATION";
    G.text(Left+22,Y+78,Title,Paper);
    auto Item=[&](int U,int W,int Row,const char *Name,bool Active,bool More=false){
        int V=ListTop+Row*RowHeight;
        if(Active) G.bar(U,V,W,RowHeight-2,0x225062);
        G.text(U+14,V+10,Active?">":" ",Gold);
        G.text(U+38,V+10,Name,Active?Paper:Ice);
        if(More) G.text(U+W-28,V+10,">",Gold);
    };
    if(T.Page==stage::Planet || T.Page==stage::Satellite)
    {
        int Items[BodyCount];
        bool Sub=T.Page==stage::Satellite;
        for(int I=0;I<PlanetCount;++I)
        {
            int Id=PlanetAt(I);
            Item(Left+20,336,I,EpochSystem.Bodies[Id].Name,I==(Sub?T.PlanetRow:T.Cursor),Children(Id,Items)>1);
        }
        if(Sub)
        {
            int Count=Children(PlanetAt(T.PlanetRow),Items);
            for(int I=0;I<Count;++I)
                Item(Axis+6,336,I,EpochSystem.Bodies[Items[I]].Name,I==T.Cursor);
        }
        else G.text(Axis+22,ListTop+12,">  HAS MOONS",Steel);
    }
    else
    {
        const char *First=T.Page==stage::Mode?"DIRECT":T.Page==stage::Next?"CHOOSE FINAL DESTINATION":
                          State->LegCount?"REPLACE CURRENT PLAN":"SAVE PLAN";
        const char *Second=T.Page==stage::Mode?"WITH STOPOVERS":T.Page==stage::Next?"ADD ANOTHER STOPOVER":"CANCEL";
        Item(Left+20,Width-40,0,First,T.Cursor==0);
        Item(Left+20,Width-40,1,Second,T.Cursor==1);
        confirmed_leg RouteLegs[ArrayCount(State->Legs)]={};
        int Legs=BuildStops(Local.Index,T.Draft,RouteLegs);
        if(T.Count)
        {
            char S[80];
            sprintf_s(S,"%d SELECTED    /    %d ORBITAL LEG%s",T.Count,Legs,Legs==1?"":"S");
            G.text(Left+32,ListTop+92,S,Gold);
            for(int I=0;I<Legs;++I)
            {
                auto &Leg=RouteLegs[I];
                sprintf_s(S,"%02d  %s > %s",I+1,EpochSystem.Bodies[Leg.Origin].Name,
                          EpochSystem.Bodies[TargetIndex(Leg.Target)].Name);
                G.text(Left+32+I/8*338,ListTop+124+I%8*21,S,Ice);
            }
        }
        else G.text(Left+32,ListTop+114,"REQUIRED TRANSFER LEGS ARE ADDED AUTOMATICALLY",Steel);
    }
    G.text(Left+22,956,T.Message[0]?T.Message:"WHEEL / ARROWS   SELECT       ENTER / CLICK   ACCEPT",
           T.Message[0]?Rust:Steel);
    G.bar(Left+20,989,Width-40,1,Rule);
    G.text(Left+22,1008,"BACKSPACE   BACK                        ESC   CANCEL",Ice);
}

internal void
Render(game_offscreen_buffer *Buffer,const game_memory *Memory)
{
    desk G={Buffer,0,0};
    const game_state *State=(const game_state *)Memory->PermanentStorage;
    const spacecraft &Ship=State->Ship;
    celestial_system System=State->LegacyStaticMap ? EpochSystem : SystemAtTime(State->SimulationSeconds);
    const celestial_body &Body=System.Bodies[LocalBody(System,Ship.Position)];
    v2 R=Ship.Position-Body.Position, V=Ship.Velocity-Body.Velocity;
    real64 Speed=Length(V), Alt=Length(R)-Body.RadiusKm;
    real64 Accel=1000.0*EngineAcceleration(DryMassKg+FuelRemaining(State),State->ThrustN);
    int Warp=1;
#if HANDMADE_INTERNAL
    const debug_conservation *Stats=DebugConservationStorage(Memory);
    if(Stats && DebugMatchesShip(*Stats,Ship))
    {
        if(Stats->TimeScale>0) Warp=Stats->TimeScale;
    }
#endif
    real64 Heading=fmod(Ship.Rotation*180/Pi64+360,360);
    const maneuver_node &Node=State->Node;
    const char *Status=State->Crashed?"IMPACT":Planner.Pending?"COMPUTING":
        Node.Cruising?"AUTO COAST":Node.Pilot==pilot_mode::Turning?"ALIGNING":
        Node.Pilot==pilot_mode::Waiting?"ARMED":Node.Pilot==pilot_mode::Burning?"BURN":
        Node.Pilot==pilot_mode::Blocked?"BLOCKED":Node.Pilot==pilot_mode::TooLate?"TOO LATE":
        Node.Pilot==pilot_mode::Complete?"COMPLETE":Node.Pilot==pilot_mode::Cancelled?"CANCELLED":
        Node.Visible()?"PREVIEW":"MANUAL";

    Outside(Buffer,System,Ship,State->Roll);
    Itinerary({Buffer,36,32},State,System,Body);
    Systems({Buffer,1352,32},State,Body,Accel,Dot(V,NormalizeOrZero(R))*1000,Status);
    Flight({Buffer,732,32},Body,Speed,Alt,Heading,Warp);
    Sight(G,State->Crashed);
    Overview({Buffer,36,630},System,State);
    Gyroscope({Buffer,36,335},*State,R);
    Freighter({Buffer,1352,554},*State);
    DrawTerminal(G,State,Body);
}
}
