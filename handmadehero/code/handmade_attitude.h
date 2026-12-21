#pragma once

namespace cockpit
{
// Relative to the local tangent. Pitch is positive when pointing away from
// the reference body. Beyond vertical the local horizon is inverted.
internal void
Gyroscope(desk G,const game_state &State,v2 Radius)
{
    v2 Up=NormalizeOrZero(Radius), F=ShipForward(State.Ship.Rotation);
    real64 Pitch=asin(fmax(-1.0,fmin(1.0,Dot(F,Up))));
    real64 Roll=State.Roll;
    real64 Bank=Roll+(Dot(v2{-F.Y,F.X},Up)>0?Pi64:0.0);
    G.text(14,8,"ATTITUDE",Gold);
    G.text(518,8,"LOCAL HORIZON",Ice,2,2);
    G.bar(14,35,504,1,Rule);
    v2 C={G.X+133.0,G.Y+159.0};
    DrawCircle(G.B,C,103,Rule);
    DrawCircle(G.B,C,84,Steel);
    for(int I=0;I<72;++I)
    {
        real64 A=I*Pi64/36;
        v2 D={sin(A),-cos(A)};
        DrawLine(G.B,C+D*102,C+D*(I%6?97:88),I%6?Steel:Ice);
    }
    // The bank pointer follows the hull. The pitch bars rotate with the sky.
    v2 Pointer={sin(Roll),-cos(Roll)},Across={-Pointer.Y,Pointer.X};
    DrawFilledTriangle(G.B,C+Pointer*88,C+Pointer*106+Across*7,C+Pointer*106-Across*7,Gold);
    v2 Horizontal={cos(Bank),-sin(Bank)},Down={sin(Bank),cos(Bank)};
    for(int I=-9;I<=9;++I)
    {
        real64 Y=1.75*(Pitch*180/Pi64-I*10);
        if(fabs(Y)>=80) continue;
        real64 W=sqrt(80*80-Y*Y);
        v2 P=C+Down*Y;
        if(I==0)
        {
            DrawLine(G.B,P-Horizontal*W,P+Horizontal*W,Ice);
            for(int J=-1;J<=1;J+=2)
                DrawLine(G.B,P+Horizontal*(J*W),P+Horizontal*(J*(W-4))+Down*7,Ice);
        }
        else
        {
            W=fmin(W,I%3?17:32);
            if(W>6)
                for(int J=-1;J<=1;J+=2)
                    DrawLine(G.B,P+Horizontal*(J*6),P+Horizontal*(J*W),I>0?Steel:0xAE7350);
        }
    }
    for(int I=-1;I<=1;I+=2)
    {
        G.bar(I<0?79:149,158,39,3,Gold);
        G.line(133+I*16,159,133+I*8,167,Gold);
    }
    DrawFilledCircle(G.B,C,3,Gold);
    auto Reading=[&](int Y,const char *Name,real64 Angle) {
        char Text[32];
        sprintf_s(Text,"%+.1f",fabs(Angle)<0.05?0.0:Angle);
        G.text(268,Y,Name,Ice);
        G.text(464,Y-4,Text,Paper,3,2);
        G.text(518,Y,"DEG",Steel,2,2);
    };
    Reading(95,"PITCH",Pitch*180/Pi64);
    Reading(151,"ROLL",Roll*180/Pi64);
    char Heading[32];
    sprintf_s(Heading,"%05.1f",fmod(round(State.Ship.Rotation*1800/Pi64)+3600,3600)/10);
    G.text(268,207,"HDG",Ice);
    G.text(464,203,Heading,Paper,3,2);
    G.text(518,207,"DEG",Steel,2,2);
}

// Three display pixels per outline pixel. Plot short connected segments
// without painting the space inside the fuselage or the exhaust.
struct hull_pen
{
    desk G;
    void segment(int X,int Y,int U,int V,uint32 Color)
    {
        int Count=abs(U-X)>abs(V-Y)?abs(U-X):abs(V-Y);
        if(!Count) Count=1;
        for(int I=0;I<=Count;++I)
        {
            int A=X+(int)round((U-X)*(real64)I/Count);
            int B=Y+(int)round((V-Y)*(real64)I/Count);
            G.bar(265+3*A,62+3*B,3,3,Color);
        }
    }
};

internal void
Exhaust(hull_pen Pen,int Nozzle,real64 Seconds,real64 Throttle)
{
    uint32 Tick=(uint32)fmod(Seconds*19.0,4294967296.0);
    uint32 Random=Seed(Tick+(uint32)(Nozzle+50)*137);
    int LengthPx=9+(int)(Throttle*11)+(Random%7);
    for(int I=-1;I<=1;I+=2)
    {
        int Prev=Nozzle+I*6;
        for(int J=1;J<=LengthPx;++J)
        {
            uint32 R=Seed(Random+J*31+I);
            int Width=(6*(LengthPx-J))/LengthPx;
            int X=Nozzle+I*(Width+(J<LengthPx?(int)(R%3):0));
            Pen.segment(Prev,99+J,X,100+J,J<6?Paper:J<LengthPx*2/3?Gold:Rust);
            Prev=X;
        }
        Pen.segment(Nozzle+I*3,100,Nozzle+I*2,106,Ice);
        Pen.segment(Nozzle+I*2,106,Nozzle,110+(Random%5),Ice);
    }
}

internal void
Freighter(desk G,const game_state &State)
{
    const bool Burning=State.ThrustN!=0;
    G.text(14,8,"LIGHT FREIGHTER",Gold);
    G.text(518,8,Burning?(State.ThrustN>0?"BURN":"REVERSE"):"COAST",Burning?Gold:Ice,2,2);
    G.bar(14,35,504,1,Rule);
    hull_pen Pen={G};
    for(int Side=-1;Side<=1;Side+=2)
    {
        auto L=[&](int X,int Y,int U,int V,uint32 Color=Ice){
            Pen.segment(Side*X,Y,Side*U,V,Color);
        };
        // Blunt pressure cabin and split windscreen.
        L(0,0,6,0); L(6,0,12,7); L(12,7,12,19); L(12,19,9,22);
        L(9,22,9,25); L(0,19,11,19,Steel);
        L(1,5,6,5,Gold); L(6,5,9,9,Gold); L(9,9,9,12,Gold);
        L(9,12,1,10,Gold); L(1,10,1,5,Gold);
        L(13,14,16,17,Steel); L(16,17,16,26,Steel);
        // Two freight pallets locked to the central spine.
        L(0,25,17,25); L(17,25,20,28); L(20,28,20,69);
        L(20,69,17,73); L(17,73,0,73);
        for(int Y=29;Y<=51;Y+=22)
        {
            L(0,Y,16,Y,Steel); L(16,Y,16,Y+18,Steel); L(16,Y+18,0,Y+18,Steel);
            L(13,Y+3,7,Y+9,Rule); L(7,Y+9,13,Y+15,Rule);
            L(1,Y+6,1,Y+12,Steel); L(1,Y+6,4,Y+6,Steel);
            L(4,Y+6,4,Y+12,Steel); L(4,Y+12,1,Y+12,Steel);
        }
        // Outboard cylindrical fuel tanks and their retaining straps.
        L(20,36,25,36); L(20,60,25,60);
        L(25,33,30,28); L(30,28,33,28); L(33,28,37,33);
        L(37,33,37,67); L(37,67,33,72); L(33,72,29,72);
        L(29,72,25,67); L(25,67,25,33);
        L(25,39,37,39,Steel); L(25,62,37,62,Steel);
        L(34,45,34,56,Steel);
        L(30,28,30,22,Steel); L(30,22,33,22,Steel); L(33,22,33,28,Steel);
        L(37,50,41,54); L(41,54,41,74); L(41,74,34,78);
        // Aft spar, twin expansion bells and gimbal joints.
        L(34,78,0,78); L(30,78,26,84); L(26,84,22,84);
        L(5,78,5,84); L(5,84,8,84); L(8,80,22,80,Steel);
        L(8,80,8,87); L(22,80,22,87); L(8,87,22,87,Steel);
        L(10,87,6,98); L(20,87,24,98); L(6,98,24,98,Burning?Gold:Ice);
        L(9,94,21,94,Steel); L(0,78,0,89,Steel); L(0,89,4,89,Steel);
        if(Burning) Exhaust(Pen,Side*15,State.SimulationSeconds,fabs(State.ThrustN)/MaxThrustN);
    }
    auto Label=[&](int X,int Y,int Side,const char *Name){
        int Bend=X+Side*24;
        G.line(X,Y,Bend,Y-24,Steel);
        G.line(Bend,Y-24,Side<0?14:518,Y-24,Steel);
        G.text(Side<0?14:518,Y-48,Name,Paper,2,Side<0?0:2);
    };
    Label(309,98,1,"COCKPIT");
    Label(209,134,-1,"CARGO");
    Label(396,238,1,"FUEL TANK");
    Label(185,343,-1,"ENGINE");
}
}
