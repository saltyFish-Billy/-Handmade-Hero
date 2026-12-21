#pragma once
namespace cockpit
{
enum class stage { Idle, Typing, Mode, Planet, Satellite, Next, Review };
struct terminal
{
    stage Page;
    char Command[32], Message[64];
    int Length, Cursor, PlanetRow, Count;
    bool PickingStop;
    route_request Draft;
};
global_variable terminal Console;
constexpr int Left=596, Right=1324, Floor=1044, ListTop=652, RowHeight=36;
constexpr int PlanetCount=8;

// Use the registry's orbital ordering, independent of the keyboard target codes.
internal int
PlanetAt(int Row)
{
    local_persist int Planets[PlanetCount];
    local_persist bool Ready;
    if(!Ready)
    {
        int Count=0;
        for(int I=0;I<SunIndex && Count<PlanetCount;++I)
        {
            if(!IsPlanet(I)) continue;
            int J=Count++;
            while(J && Registry.Links[SolarIndex(Planets[J-1])-1].Orbit.SemiMajorKm >
                       Registry.Links[SolarIndex(I)-1].Orbit.SemiMajorKm)
            {
                Planets[J]=Planets[J-1]; --J;
            }
            Planets[J]=I;
        }
        Assert(Count==PlanetCount);
        Ready=true;
    }
    return Planets[Row];
}

internal int
Children(int Planet,int *Items)
{
    int Count=1;
    Items[0]=Planet;
    for(int I=0;I<SunIndex;++I)
        if(Registry.Links[SolarIndex(I)-1].Parent==SolarIndex(Planet))
            Items[Count++]=I;
    return Count;
}

internal void
Prompt(terminal &T,const char *Message)
{
    T={};
    strcpy_s(T.Message,Message);
}

internal void
Go(terminal &T,stage Next,int Row=0)
{
    T.Page=Next;
    T.Cursor=Row;
    T.Message[0]=0;
}

internal bool
Handle(terminal &T,const game_state *State,game_input *Input,hud_event Event,int A,int B)
{
    bool Click=Event==hud_event::Click;
    bool InWindow=Click && A>=Left && A<Right && B>=912 && B<Floor;
    if(Event==hud_event::Close) { T={}; return false; }
    if(T.Page==stage::Idle)
    {
        if(InWindow || Event==hud_event::Focus || (Event==hud_event::Character && A=='/'))
        {
            Go(T,stage::Typing); return true;
        }
        // Starting "plan" works without a click. Keep Shift+P for clearing.
        if(Event!=hud_event::Character || A!='p' || B ||
           (TransferSelected(State) && !State->Node.Visible())) return false;
        Go(T,stage::Typing);
    }
    if(Event==hud_event::Escape || Event==hud_event::Focus)
    {
        Prompt(T,"cancelled"); return true;
    }
    if(T.Page==stage::Typing)
    {
        if(Click && !InWindow) T={};
        if(Event==hud_event::Character && T.Length+1<(int)sizeof(T.Command))
        {
            T.Command[T.Length++]=(char)A;
            T.Command[T.Length]=0;
        }
        if(Event==hud_event::Back && T.Length) T.Command[--T.Length]=0;
        if(Event==hud_event::Enter)
        {
            if(strcmp(T.Command,"plan")==0) Go(T,stage::Mode);
            else if(T.Length) Prompt(T,"unknown command   /   try plan");
            else T={};
        }
        return true;
    }

    int Items[BodyCount];
    int Count=T.Page==stage::Planet?PlanetCount:T.Page==stage::Satellite?
        Children(PlanetAt(T.PlanetRow),Items):2;
    if(Event==hud_event::Up || Event==hud_event::Down)
    {
        T.Cursor=(T.Cursor+Count+(Event==hud_event::Down?1:-1))%Count;
        T.Message[0]=0;
        return true;
    }
    if(Event==hud_event::Back)
    {
        if(T.Page==stage::Satellite) Go(T,stage::Planet,T.PlanetRow);
        else if(T.Page==stage::Review || T.Page==stage::Next)
        {
            T.PickingStop=T.Page==stage::Next;
            T.Draft.Stops[--T.Count]=0;
            Go(T,stage::Planet,T.PlanetRow);
        }
        else if(T.Page==stage::Mode) Go(T,stage::Typing);
        else Go(T,T.Count?stage::Next:stage::Mode);
        return true;
    }
    if(Click)
    {
        if(A<Left+20 || A>=Right-20 || B<ListTop) return true;
        int Row=(B-ListTop)/RowHeight;
        if(T.Page==stage::Planet || T.Page==stage::Satellite)
        {
            if(A<Axis && Row<PlanetCount) Go(T,stage::Planet,Row);
            else if(A>=Axis && T.Page==stage::Satellite && Row<Count) T.Cursor=Row;
            else return true;
        }
        else if(Row<Count) T.Cursor=Row;
        else return true;
    }
    else if(Event!=hud_event::Enter) return true;

    if(T.Page==stage::Mode || T.Page==stage::Next)
    {
        T.PickingStop=T.Cursor==1;
        Go(T,stage::Planet);
        return true;
    }
    int Origin=LocalBody(SystemAtTime(State->SimulationSeconds),State->Ship.Position);
    if(T.Page==stage::Review)
    {
        if(T.Cursor) {Prompt(T,"cancelled"); return true;}
        if(State->Node.Automatic() || State->Node.Cruising || Planner.Pending || State->Crashed)
        {
            strcpy_s(T.Message,"flight busy   /   finish maneuver first");
            return true;
        }
        int Legs=BuildStops(Origin,T.Draft,nullptr);
        if(!Legs) {strcpy_s(T.Message,"invalid route   /   backspace to edit"); return true;}
        Input->Maneuver={};
        Input->Maneuver.Itinerary=T.Draft;
        Input->Maneuver.TargetAction=SetItinerary;
        T={};
        sprintf_s(T.Message,"plan saved   /   %d leg%s   /   M estimate",Legs,Legs==1?"":"s");
        return true;
    }
    int Destination=0;
    if(T.Page==stage::Planet)
    {
        T.PlanetRow=T.Cursor;
        Destination=PlanetAt(T.Cursor);
        if(Children(Destination,Items)>1)
        {
            Go(T,stage::Satellite);
            return true;
        }
    }
    else Destination=Items[T.Cursor];
    int From=T.Count?TargetIndex(T.Draft.Stops[T.Count-1]):Origin;
    if(From==Destination)
    {
        strcpy_s(T.Message,"already here   /   choose another body");
        return true;
    }
    route_request Trial=T.Draft;
    Trial.Stops[T.Count]=TargetCode(Destination);
    int Legs=BuildStops(Origin,Trial,nullptr);
    if(!Legs || (T.PickingStop && Legs>=(int)ArrayCount(Trial.Stops)))
    {
        strcpy_s(T.Message,"route too long   /   backspace to edit");
        return true;
    }
    ++T.Count;
    T.Draft=Trial;
    Go(T,T.PickingStop?stage::Next:stage::Review);
    return true;
}

#if HANDMADE_SLOW
internal void
TestTerminal()
{
    int Bodies=0;
    for(int I=0;I<PlanetCount;++I)
    {
        int Id=PlanetAt(I), Options[BodyCount];
        Assert(IsPlanet(Id) && Id!=SunIndex);
        Bodies+=Children(Id,Options);
        Assert(Options[0]==Id);
    }
    Assert(Bodies==BodyCount-1 && PlanetAt(2)==EarthIndex);
    game_memory Memory={};
    game_state State={};
    State.Ship=MakeInitialShip(Earth,true);
    terminal T={};
    game_input Input={};
    auto Key=[&](hud_event E,int A=0,int B=0) {
        bool Handled=Handle(T,&State,&Input,E,A,B);
        Assert(Handled);
    };
    auto Plan=[&](){
        for(const char *P="plan";*P;++P) Key(hud_event::Character,*P);
        Key(hud_event::Enter);
        Assert(T.Page==stage::Mode);
    };
    auto Click=[&](int I,bool Sub=false) {
        Key(hud_event::Click,Sub?Axis+60:Left+50,ListTop+RowHeight*I+8);
    };
    Plan();
    Click(0); Click(2); Click(0,true);
    Assert(T.Page==stage::Satellite && T.Count==0); // Already orbiting Earth
    Click(1,true);
    Assert(T.Page==stage::Review && !Input.Maneuver.TargetAction && !State.LegCount);
    Key(hud_event::Enter);
    Assert(Input.Maneuver.TargetAction==SetItinerary);
    UpdateFlight(Earth,&State,&Input,1.0/120,&Memory);
    Assert(State.LegCount==1 && State.Legs[0].Target==TargetCode(MoonIndex));
    Input={};
    Plan();
    Click(0); Click(1); Key(hud_event::Escape);
    Assert(State.LegCount==1 && !Input.Maneuver.TargetAction);
    Plan();
    Key(hud_event::Down); Key(hud_event::Enter);
    Click(2); Click(1,true);
    Assert(T.Page==stage::Next);
    Click(0); Click(3); Click(0,true);
    Assert(T.Page==stage::Review && T.Count==2);
    Key(hud_event::Enter);
    UpdateFlight(Earth,&State,&Input,1.0/120,&Memory);
    Assert(State.LegCount==3 && State.Legs[1].Origin==MoonIndex &&
           State.Legs[1].Target==TargetCode(EarthIndex) &&
           State.Legs[2].Target==TargetCode(PlanetAt(3)));
}
#endif
}

extern "C" __declspec(dllexport) bool
GameHUDInput(const game_memory *Memory,game_input *Input,hud_event Event,int A,int B)
{
    return cockpit::Handle(cockpit::Console,(const game_state *)Memory->PermanentStorage,
                           Input,Event,A,B);
}
