#pragma once

namespace cockpit
{
constexpr int Axis=GameViewWidth/2, Eye=GameViewHeight/2, Lens=575, Bottom=GameViewHeight;
static_assert(Bottom%6==0, "Both sampling steps must fit the viewport");

inline uint32 Seed(uint32 K)
{
    K^=K>>16; K*=0x21f0aaad; K^=K>>15; K*=0x735a2d97;
    return K^(K>>15);
}

inline uint32 Tint(uint32 A,uint32 B,int T)
{
    T=T<0?0:T>256?256:T;
    return ((((A&0xff00ff)*(256-T)+(B&0xff00ff)*T)>>8)&0xff00ff) |
           ((((A&0xff00)*(256-T)+(B&0xff00)*T)>>8)&0xff00);
}

// Inertial directions. Right is perpendicular to the orbital plane.
// A complete rotation returns exactly the same sky, including the poles.
struct star { v2 XY; real64 Z; uint32 RGB; };
struct sky_data
{
    star Stars[24000];
    uint8 Noise[512*512];
    uint8 Weather[1024*1024];
    sky_data()
    {
        uint32 N=0;
        for(auto &S:Stars)
        {
            real64 A=Seed(++N)*(2*Pi64/4294967296.0);
            real64 Z=Seed(++N)/2147483648.0-1;
            real64 R=sqrt(1-Z*Z);
            S.XY={R*cos(A),R*sin(A)}; S.Z=Z;
            uint32 K=Seed(++N);
            int Power=(int)(K%217);
            S.RGB=Tint(0x121B29,K&256?0xADD6FF:0xFFF2DB,24+Power*Power*Power/44000);
        }
        // Periodic value noise in surface coordinates. Only the material is cached.
        for(int Y=0;Y<512;++Y)
        for(int X=0;X<512;++X)
        {
            int Sum=0;
            for(int Size=64,Weight=9;Size;Size/=2,--Weight)
            {
                int Mask=512/Size-1, I=X/Size, J=Y/Size;
                auto Corner=[&](int U,int V){
                    return (int)(Seed((U&Mask)+512*(V&Mask)+Size*262144)&255);
                };
                int A=X%Size, B=Y%Size;
                int L=Corner(I,J)*(Size-A)+Corner(I+1,J)*A;
                int R=Corner(I,J+1)*(Size-A)+Corner(I+1,J+1)*A;
                Sum+=Weight*(L*(Size-B)+R*B)/(Size*Size);
            }
            Noise[Y*512+X]=(uint8)(Sum/42);
        }
        // Warp the sampling axes at two scales to break up the lattice.
        for(int Y=0;Y<1024;++Y)
        for(int X=0;X<1024;++X)
        {
            int U=X+Sample(X/2,Y/2)/2+Sample(Y,X)/5;
            int V=Y+Sample(Y/2+73,X/2)/2+Sample(X+17,Y)/5;
            int M=Sample(U/2,V/2)*6+Sample(U,V)*3+Sample(3*U,3*V);
            Weather[1024*Y+X]=(uint8)(M/10);
        }
    }
    int Sample(int X,int Y) const {return Noise[(X&511)+((Y&511)<<9)];}
};
global_variable sky_data Sky;

// Project fixed world directions onto the rolled cockpit axes.
struct bank_axes
{
    real64 C,S;
    v2 Screen(real64 Right,real64 Down) const
    {
        return {C*Right+S*Down,C*Down-S*Right};
    }
};

internal void
Firmament(game_offscreen_buffer *B,v2 F,v2 Down,bank_axes Bank)
{
    for(int Y=0;Y<Bottom;++Y) DrawSpan(B,Y,0,1920,0x03060D);
    for(const auto &S:Sky.Stars)
    {
        real64 Depth=Dot(S.XY,F);
        if(Depth<0.43) continue;
        v2 P=Bank.Screen(S.Z,Dot(S.XY,Down));
        int X=Axis+(int)round(Lens*P.X/Depth);
        int Y=Eye+(int)round(Lens*P.Y/Depth);
        if(X<3 || X>=1917 || Y<3 || Y>=Bottom-3) continue;
        PixelRow(B,Y)[X]=S.RGB;
        if((S.RGB&255)>228)
        {
            for(int I=-2;I<=2;++I) if(I)
            {
                uint32 C=Tint(0x03060D,S.RGB,abs(I)==1?83:27);
                PixelRow(B,Y+I)[X]=C; PixelRow(B,Y)[X+I]=C;
            }
        }
    }
}

// Intersect rolled camera rays with the sphere in planet-radius units.
internal void
Globe(game_offscreen_buffer *B,const celestial_body &Body,v2 Offset,v2 F,v2 Down,v2 Light,bank_axes Bank)
{
    real64 Radius=Body.RadiusKm;
    real64 Z=Dot(Offset,F)/Radius, H=Dot(Offset,Down)/Radius;
    v2 Center=Bank.Screen(0,H);
    real64 K=fmax(0.000001,Z*Z+H*H-1);
    bool Solar=Body.Index==SunIndex, Blue=Body.Index==EarthIndex;
    if(Z<=-1) return;
    if(K>Lens*Lens*4 && Z>0)
    {
        real64 Px=Axis+Lens*Center.X/Z, Py=Eye+Lens*Center.Y/Z;
        if(Px>=0 && Px<GameViewWidth && Py>=0 && Py<Bottom) PixelRow(B,(int)Py)[(int)Px]=Body.Color;
        return;
    }
    real64 SunZ=Dot(Light,F),SunH=Dot(Light,Down);
    int Step=K<0.45 && Z>0.6?3:2;
    real64 Halo=Blue?0.065:Solar?3:0;
    real64 Bound=K-Halo, Quad=Bound-Center.X*Center.X;
    for(int Y=0;Y<Bottom;Y+=Step)
    {
        real64 V=Y-Eye, Mid=Lens*Z+V*Center.Y;
        if(Mid+Axis*fabs(Center.X)<=0) continue;
        real64 D=Lens*Lens+V*V;
        int Left=-Axis,Right=Axis;
        // For a closed horizontal slice solve the two tangent rays. A limb
        // crossing the eye plane can cover either edge, so test the full row.
        if(Quad>1.e-9)
        {
            real64 Det=Bound*(Mid*Mid-Quad*D);
            if(Det<0) continue;
            real64 Half=sqrt(Det), Shift=Mid*Center.X;
            real64 Lo=(Shift-Half)/Quad, Hi=(Shift+Half)/Quad;
            if(Lo>=Axis || Hi<-Axis) continue;
            Left=(int)floor(fmax(-Axis,Lo)/Step)*Step;
            Right=(int)floor(fmin(Axis,Hi)/Step)*Step+Step;
            if(Right>Axis) Right=Axis;
        }
        uint32 *Row=PixelRow(B,Y), *Next=PixelRow(B,Y+1);
        for(int X=Left;X<Right;X+=Step)
        {
            real64 Q=Mid+X*Center.X;
            if(Q<=0) continue;
            real64 L=D+X*X;
            real64 Disc=Q*Q-K*L;
            int U=Axis+X;
            if(Disc<0)
            {
                if(Halo>0 && Disc>-Halo*L)
                {
                    real64 T=1+Disc/(Halo*L);
                    int A=(int)(T*T*(Solar?175:130));
                    for(int I=U;I<U+Step;++I)
                    {
                        uint32 C=Solar?0xFFAC54:0x66BAFF;
                        for(int J=0;J<Step && Y+J<Bottom;++J){uint32 &Pixel=PixelRow(B,Y+J)[I]; Pixel=Tint(Pixel,C,A);}
                    }
                }
                continue;
            }
            real64 Root=sqrt(Disc), T=K/(Q+Root);
            real64 A=T*Lens-Z, J=T*(Bank.S*X+Bank.C*V)-H;
            v2 N=F*A+Down*J;
            int S=(int)((T*(Bank.C*X-Bank.S*V)+2)*1520), P=(int)((N.X+0.63*N.Y+2)*1520);
            int Cloud=Sky.Weather[(S&1023)+((P&1023)<<10)];
            real64 Day=fmax(0.0,A*SunZ+J*SunH);
            uint32 Ground=Tint(Blue?0x09407B:Body.Color,0xF5F2DE,(Cloud-115)*(Blue?5:2));
            uint32 C=Tint(0x040911,Ground,(int)(57+Day*190));
            if(Blue) C=Tint(C,0xB8E8FF,(int)((100+145*Day)/(1+Disc*100/L)));
            if(Solar) C=Tint(0xFFD475,0xFFFFEF,130+Cloud/2);
            Row[U]=Row[U+1]=Next[U]=Next[U+1]=C;
            if(Step==3)
            {
                Row[U+2]=Next[U+2]=C;
                if(Y+2<Bottom)
                {
                    uint32 *Last=PixelRow(B,Y+2);
                    Last[U]=Last[U+1]=Last[U+2]=C;
                }
            }
        }
    }
}

struct apparent_body
{
    int Id;
    real64 Distance, Bearing, HalfAngle;
};

internal int
VisibleBodies(apparent_body *View,const celestial_system &System,v2 Position,v2 F,v2 Down,bank_axes Bank={1,0})
{
    const real64 SidePlane=hypot(Axis,Lens), VerticalPlane=hypot(Eye,Lens);
    int Count=0;
    for(int I=0;I<BodyCount;++I)
    {
        const celestial_body &Body=System.Bodies[I];
        v2 R=Body.Position-Position;
        real64 D=Length(R);
        if(D<=0) continue;
        real64 Z=Dot(R,F), H=Dot(R,Down);
        v2 Center=Bank.Screen(0,H);
        if(Lens*fabs(Center.X)-Axis*Z>SidePlane*Body.RadiusKm ||
           Lens*fabs(Center.Y)-Eye*Z>VerticalPlane*Body.RadiusKm) continue;
        real64 Bearing=atan2(H,Z);
        real64 Half=asin(fmin(1.0,Body.RadiusKm/D));

        int J=Count++;
        while(J && View[J-1].Distance>D) {View[J]=View[J-1]; --J;}
        View[J]={I,D,Bearing,Half};
    }

    // Spheres share the orbital plane at every bank angle. A nearer angular
    // disc can eclipse another, including when both are smaller than a pixel.
    int Visible=0;
    for(int I=0;I<Count;++I)
    {
        apparent_body Far=View[I];
        bool Hidden=false;
        for(int J=0;J<Visible;++J)
        {
            const apparent_body &Near=View[J];
            real64 Gap=fabs(Far.Bearing-Near.Bearing);
            if(Gap+Far.HalfAngle<=Near.HalfAngle) {Hidden=true; break;}
        }
        if(!Hidden) View[Visible++]=Far;
    }
    return Visible;
}

internal void
Outside(game_offscreen_buffer *B,const celestial_system &System,const spacecraft &Ship,real64 Roll)
{
    v2 F=ShipForward(remainder(Ship.Rotation,2*Pi64)),Down={-F.Y,F.X};
    bank_axes Bank={cos(Roll),sin(Roll)};
    Firmament(B,F,Down,Bank);
    apparent_body View[BodyCount];
    int Count=VisibleBodies(View,System,Ship.Position,F,Down,Bank);
    for(int I=Count-1;I>=0;--I)
    {
        const auto &Body=System.Bodies[View[I].Id];
        Globe(B,Body,Body.Position-Ship.Position,F,Down,
              NormalizeOrZero(System.Bodies[SunIndex].Position-Body.Position),Bank);
    }
}

#if HANDMADE_SLOW
internal void
TestViewport()
{
    apparent_body View[BodyCount];
    auto Find=[&](v2 Position,v2 F,int Id,bank_axes Bank={1,0})->const apparent_body *{
        int Count=VisibleBodies(View,EpochSystem,Position,F,{-F.Y,F.X},Bank);
        for(int I=0;I<Count;++I)
            if(View[I].Id==Id) return &View[I];
        return nullptr;
    };
    // At epoch Earth, the starting ship and the Moon lie on the same axis.
    v2 Start=MakeInitialShip(Earth).Position;
    Assert(!Find(Start,{0,1},MoonIndex));
    // At 45 degrees the Moon fits along the wide axis only.
    v2 Diagonal=ShipForward(-Pi64/4);
    Assert(!Find(Start,Diagonal,MoonIndex));
    Assert(Find(Start,Diagonal,MoonIndex,{0,1}));
    Assert(Find(Start,Diagonal,MoonIndex,{0,-1}));
    Assert(!Find(Start*(-1),{1,0},MoonIndex));
    const apparent_body *Moon=Find(Start,{1,0},MoonIndex);
    Assert(Moon && Moon->HalfAngle>0);
    Assert(fabs(sin(Moon->HalfAngle)*Moon->Distance-MoonAtEpoch.RadiusKm)<1.e-6);
    for(const auto &Body:EpochSystem.Bodies)
    {
        v2 Position=Body.Position-v2{0,3*Body.RadiusKm};
        const apparent_body *Disc=Find(Position,{0,1},Body.Index);
        Assert(Disc);
        Assert(fabs(sin(Disc->HalfAngle)-1.0/3)<1.e-7);
    }
}
#endif
}
