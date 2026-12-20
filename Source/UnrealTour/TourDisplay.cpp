#include "TourMode.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/PlayerController.h"

namespace
{
    const FName ExitButton(TEXT("ExitAutoDrive"));

    FString ClockText(double Seconds)
    {
        const int32 Ms=FMath::RoundToInt32(Seconds*1000.);
        return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,(Ms/1000)%60,Ms%1000);
    }

    FString Percent(float Amount)
    {
        return FString::Printf(TEXT("%d%%"),FMath::RoundToInt(100.f*Amount));
    }
}

void ATourDisplay::NotifyHitBoxClick(FName BoxName)
{
    Super::NotifyHitBoxClick(BoxName);
    if (BoxName==ExitButton)
        if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
            Car->ExitAutoDrive(TEXT("button"));
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    const auto* Car=Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas || Car->bInspect || Car->Route.Length<=0.) return;
    const auto& Lap=Car->Lap;
    const auto& Road=Car->Route;

    // Design units in a 1600 x 900 safe frame, keeping instruments against
    // their own edges for tall and ultrawide displays.
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    if (S<=0) return;
    const float W=Canvas->SizeX/S, H=Canvas->SizeY/S, Mid=W*.5f;
    const FLinearColor White(.98f,.99f,1), Mist(.76f,.83f,.91f);
    const FLinearColor Shadow(.001f,.004f,.009f,.72f), Line(1,1,1,.27f);
    const FLinearColor Mint(.12f,1.f,.63f), Red(1.f,.065f,.042f), Amber(1.f,.49f,.06f);
    const FLinearColor Ice(.27f,.78f,1.f);
    auto Rect=[&](float X,float Y,float Width,float Height,FLinearColor Ink)
    {
        if (Width>0 && Height>0) DrawRect(Ink,X*S,Y*S,Width*S,Height*S);
    };
    // Rasterize the typeface at output resolution to keep the large speed readout crisp.
    auto Label=[&](const FString& Str,float X,float Y,float Size,FLinearColor Ink,
                   const TCHAR* Style=TEXT("Bold"),bool Center=true)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(),FMath::Max(6.f,FMath::RoundToFloat(Size*S)),FName(Style));
        FCanvasTextStringViewItem Text(FVector2D(FMath::RoundToFloat(X*S),FMath::RoundToFloat(Y*S)),
            FStringView(Str),Font,Ink);
        Text.bCentreX=Center;
        Text.bCentreY=true;
        Text.EnableShadow(Shadow,FVector2D(0,FMath::Max(1.f,S)));
        Canvas->DrawItem(Text);
    };

    // Session data is local to this car. Only clean laps advance the counter.
    Rect(36,36,78,70,Shadow);
    Rect(115,36,185,70,Shadow);
    Rect(36,36,4,70,Car->bAutoDrive ? Ice : White);
    Label(TEXT("LAP"),77,53,10,Mist);
    Label(FString::Printf(TEXT("%02d"),Lap.Count+1),77,81,24,White,TEXT("BoldItalic"));
    Label(TEXT("LAST"),130,55,10,Mist,TEXT("Bold"),false);
    Label(TEXT("BEST"),130,86,10,Mist,TEXT("Bold"),false);
    Label(Lap.Last>0 ? ClockText(Lap.Last) : TEXT("-:--.---"),237,55,14,White);
    Label(Lap.Best>0 ? ClockText(Lap.Best) : TEXT("-:--.---"),237,86,14,Mint);
    Rect(130,70,154,1,Line);
    if (Car->bAutoDrive)
    {
        const FVector2D Origin(36*S,116*S), Size(156*S,46*S);
        AddHitBox(Origin,Size,ExitButton,true);
        float X=0,Y=0;
        const bool Hover=PlayerOwner->GetMousePosition(X,Y) && GetHitBoxAtCoordinates(FVector2D(X,Y),true);
        Rect(36,116,156,46,Hover ? FLinearColor(.84f,.075f,.04f) : FLinearColor(.42f,.025f,.012f,.95f));
        Rect(36,116,4,46,Red);
        Label(TEXT("EXIT"),81,139,17,White);
        Rect(121,126,60,26,Shadow);
        Label(TEXT("Esc"),151,139,13,White);
    }
    Rect(Mid-95,39,190,46,FLinearColor(.003f,.008f,.014f,.55f));
    Label(ClockText(Lap.Elapsed),Mid,62,23,Lap.bValid ? White : Amber,TEXT("Regular"));
    Rect(Mid-95,84,190,2,Line);
    Rect(Mid-95,84,190*Lap.Previous/Road.Length,2,Lap.bValid ? Ice : Amber);
    if (!Lap.bValid || Car->bWrongWay)
    {
        Rect(Mid-95,89,190,28,Shadow);
        Label(Car->bWrongWay ? TEXT("WRONG WAY") : TEXT("LAP INVALID"),Mid,103,12,Amber);
    }

    // Map and direction marker share the actual projected world coordinates.
    const FVector2D Span=Road.Bounds.GetSize();
    const double PixelsPerCm=FMath::Min(260./Span.X,140./Span.Y)*S;
    const FVector2D Centre((W-169.)*S,108.*S);
    const auto Screen=[&](FVector2D P) {return Centre+(P-Road.Bounds.GetCenter())*PixelsPerCm;};
    for (int32 Pass=0; Pass<2; ++Pass)
    {
        auto From=Screen(Road.Points[0]);
        const int32 N=Road.Points.Num()-1;
        for (int32 I=0; I<N; I+=6)
        {
            const auto To=Screen(Road.Points[FMath::Min(N,I+6)]);
            DrawLine(From.X,From.Y,To.X,To.Y,Pass ? White : Shadow,(Pass?3.f:5.5f)*S);
            From=To;
        }
    }
    const FVector2D GridMark=Screen(Road.Points[0]);
    DrawLine(GridMark.X,GridMark.Y-6*S,GridMark.X,GridMark.Y+6*S,White,3*S);
    const FVector2D P=Screen(FVector2D(Car->GetActorLocation()));
    const FVector2D D=FVector2D(Car->GetActorForwardVector()).GetSafeNormal();
    const FVector2D L(-D.Y,D.X);
    for (int32 Pass=0; Pass<2; ++Pass)
    {
        const auto Tip=P+D*(8.*S);
        for (const int Side : {-1,1})
        {
            const auto Tail=P-D*(6.*S)+L*(Side*6.*S);
            DrawLine(Tip.X,Tip.Y,Tail.X,Tail.Y,Pass?Red:Shadow,(Pass?5.f:8.f)*S);
        }
    }

    // A shallow fade keeps the road visible behind the controls.
    for (int32 I=0; I<40; ++I)
        Rect(0,H-160+I*4,W,4,FLinearColor(.001f,.004f,.009f,.75f*FMath::SmoothStep(0.f,36.f,float(I))));
    const float Y=H-57;
    Label(FString::FromInt(FMath::RoundToInt(Car->Speed)),Mid,Y-12,40,White,TEXT("BoldItalic"));
    Label(TEXT("KM/H"),Mid,Y+22,10,Mist);
    auto Pedal=[&](float X,const TCHAR* Name,float Amount,FLinearColor Color)
    {
        Label(Name,X,Y-13,12,White,TEXT("Bold"),false);
        Label(Percent(Amount),X+148,Y-14,16,Amount>.005f ? Color : White);
        Rect(X,Y+8,176,8,Line);
        Rect(X,Y+8,176*Amount,8,Color);
        for (int32 I=1; I<10; ++I) Rect(X+17.6f*I,Y+8,1,8,Shadow);
    };
    Pedal(Mid-280,TEXT("BRAKE"),Car->BrakeInput,Red);
    Pedal(Mid+104,TEXT("THROTTLE"),Car->ThrottleInput,Mint);
    const float Turn=Car->SteeringInput;
    const TCHAR* Side=Turn<-.005f ? TEXT("L  ") : Turn>.005f ? TEXT("R  ") : TEXT("");
    Label(TEXT("STEERING"),W-232,Y-13,12,White,TEXT("Bold"),false);
    Label(FString(Side)+Percent(FMath::Abs(Turn)),W-87,Y-14,14,White);
    Rect(W-232,Y+10,180,4,Line);
    Rect(W-143,Y+6,2,12,White);
    Rect(W-142+FMath::Min(0.f,Turn*90),Y+10,FMath::Abs(Turn)*90,4,Ice);
    Rect(W-145+90*Turn,Y+5,6,14,Ice);
    Rect(42,Y-23,4,39,Car->bAutoDrive ? Ice : White);
    const TCHAR* Status=Car->bRecovering ? TEXT("RECOVERING") : Car->bAutoDrive ? TEXT("AI DRIVER") : TEXT("MANUAL");
    Label(Status,59,Y-12,14,Car->bRecovering ? Amber : Car->bAutoDrive ? Ice : White,TEXT("BoldItalic"),false);
    Label(Car->bAutoDrive ? FString::Printf(TEXT("LAPS COMPLETE   %d"),Lap.Count) : TEXT("SUMMIT  /  GT"),
        59,Y+10,10,Mist,TEXT("Bold"),false);
}
