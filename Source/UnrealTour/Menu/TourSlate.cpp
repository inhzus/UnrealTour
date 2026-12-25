#include "../HUD/TourDisplayInternal.h"
#include "TourMenuStage.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Animation/CurveSequence.h"

class STourRoot final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(STourRoot) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&)
    {
        SetCanTick(false);
        Reveal=Sequence.AddCurve(0.f,.19f,ECurveEaseFunction::QuadOut);
    }

    void Hover(TourUI::FArea Area)
    {
        Hovered=Area;
    }

    void Present(ATourDriver& Driver)
    {
        Owner=&Driver;
        Hovered={};
        const int Next=Driver.IsSettingsOpen()?3:Driver.IsInMenu()?int(Driver.MenuPage):4;
        if (Page!=Next)
        {
            Page=Next;
            auto Panels=SNew(SOverlay);
            static FSlateRoundedBoxBrush Fallback(TourUI::RGB(0x09111c,.92f),16.f);
            auto Blur=[&](TourUI::FArea R,int Radius,float Strength,int32 Kernel)
            {
                Panels->AddSlot().Padding(FMargin(R.X,R.Y,1600-R.X-R.W,900-R.Y-R.H))
                [SNew(SBackgroundBlur).BlurStrength(Strength).BlurRadius(TOptional<int32>(Kernel))
                    .CornerRadius(FVector4(Radius,Radius,Radius,Radius))
                    .LowQualityFallbackBrush(&Fallback)];
            };
            if (Page==3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Drawer,22,28.f,96);
            }
            else if (Page==1)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::FArea{60,729,551,94},16,10.f,33);
                Blur(TourUI::FArea{625,729,571,94},44,10.f,33);
            }
            else if (Page<3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Dock,16,10.f,33);
                if (Page==2)
                {
                    Blur(TourUI::FArea{60,119,493,146},17,18.f,64);
                    Blur(TourUI::FArea{1190,123,350,305},18,28.f,96);
                }
            }
            ChildSlot[Panels];
            if (Page!=4) Sequence.Play(AsShared());
        }
        Invalidate(EInvalidateWidgetReason::Paint);
    }
    virtual int32 OnPaint(const FPaintArgs& Args,const FGeometry& Geo,const FSlateRect& Clip,
        FSlateWindowElementList& List,int32 Z,const FWidgetStyle& Style,bool Enabled) const override
    {
        Z=SCompoundWidget::OnPaint(Args,Geo,Clip,List,Z,Style,Enabled)+1;
        const auto* Car=Owner.Get();
        if (!Car) return Z;
        const TourUI::FPanel P{Geo,List,Z};
        if (Page==4) P.Broadcast(*Car);
        else if (Page==3) P.Settings(*Car);
        else P.Menu(*Car);
        if (Hovered.W>0)
            P.Box(Hovered.X,Hovered.Y+Hovered.H-3,Hovered.W,3,TourUI::Lime,1,3);
        if (Page<4 && Sequence.IsPlaying())
            FSlateDrawElement::MakeBox(List,Z+4,Geo.ToPaintGeometry(),FCoreStyle::Get().GetBrush("WhiteBrush"),
                ESlateDrawEffect::None,TourUI::RGB(0x050c16,.35f*(1.f-Reveal.GetLerp())));
        return Z+4;
    }
private:
    TourUI::FArea Hovered{};
    TWeakObjectPtr<ATourDriver> Owner;
    int Page=-1;
    FCurveSequence Sequence;
    FCurveHandle Reveal;
};

void ATourDisplay::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Layer && GetWorld() && GetWorld()->GetGameViewport())
        GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Layer.ToSharedRef());
    Layer.Reset();
    Root.Reset();
    Super::EndPlay(Reason);
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    using namespace TourUI;
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    auto* Viewport=GetWorld()->GetGameViewport();
    if (!Canvas || !Viewport || !FSlateApplication::IsInitialized()) return;
    if (!Car || (!Car->IsSettingsOpen() && (Car->IsInMenu()?Car->bMenuOverlay:
        !Car->Settings.bHud || Car->bInspect || Car->Route.Length<=0.)))
    {
        if (Layer) Layer->SetVisibility(EVisibility::Collapsed);
        return;
    }
    if (!Root)
    {
        Layer=SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
            [SNew(SBox).WidthOverride(1600).HeightOverride(900)[SAssignNew(Root,STourRoot)]];
        Viewport->AddViewportWidgetContent(Layer.ToSharedRef(),10);
    }
    Layer->SetVisibility(EVisibility::HitTestInvisible);
    Root->Present(*Car);
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    const V Offset((Canvas->SizeX-1600*S)/2,(Canvas->SizeY-900*S)/2);
    float MX=0, MY=0;
    const bool Pointer=S>0 && PlayerOwner && PlayerOwner->bShowMouseCursor && PlayerOwner->GetMousePosition(MX,MY);
    if (Car->IsSettingsOpen())
    {
        if (Pointer)
        {
            const V P=(V(MX,MY)-Offset)/S;
            if (Car->SettingsMenu.bDirty && ApplyBtn.Contains(P)) Root->Hover(ApplyBtn);
            else if (Car->SettingsMenu.Category==int(TourSettings::ECategory::CameraDisplay))
            {
                for (const FArea& Tile:UpscaleTiles)
                    if (Tile.Contains(P)) { Root->Hover(Tile); break; }
            }
        }
        return;
    }
    auto Hit=[&](FName Id,float X,float Y,float W,float H)
    {
        const FArea Bounds{X,Y,W,H};
        if (Pointer && Bounds.Contains((V(MX,MY)-Offset)/S)) Root->Hover(Bounds);
        AddHitBox(Offset+V(X,Y)*S,V(W,H)*S,Id,true);
    };
    if (!Car->IsInMenu())
    {
        if (Car->IsSpectatorSession())
        {
            int I=0;
            for (const auto& Row:Car->GetStandings())
                Hit(FName(*FString::Printf(TEXT("SpectateCar%d"),Row.CarIndex)),48,108+43*I++,348,40);
            Hit("PrevCar",48,774,120,84); Hit("NextCar",518,774,145,84);
        }
        if (Car->bAutoDrive) Hit("ExitAutoDrive",48,Car->IsMultiCarSession()?121+43*Car->GetStandings().Num():111,190,40);
        return;
    }
    const bool Home=Car->MenuPage==TourMenu::EPage::Home, Garage=Car->MenuPage==TourMenu::EPage::Vehicle;
    Hit("Home",470,25,140,66); Hit("OpenVehicle",620,25,140,66);
    Hit("OpenTrack",770,25,140,66); Hit("MenuSettings",920,25,140,66);
    Hit(Home?"MenuStart":"Confirm",1216,729,324,94);
    Hit(Home?"MenuQuit":"PageBack",1370,840,170,42);
    if (Home)
    {
        Hit("Mode",612,729,209,94);
        Hit("LessAI",822,729,81,94); Hit("MoreAI",904,729,91,94); Hit("Difficulty",996,729,200,94);
    }
    else if (!Garage)
    {
        Hit("LessAI",620,729,180,94); Hit("MoreAI",801,729,187,94); Hit("Difficulty",996,729,200,94);
    }
    if (Home || Garage)
    {
        for (int I=0;I<GetVehicle(Car->Menu).Paints.Num();++I)
            Hit(FName(*FString::Printf(TEXT("MenuPaint%d"),I)),Garage?820+I*49:75+I*45,Garage?756:249,40,40);
    }
    if (Home)
    {
        Hit("MenuVehiclePrev",461,161,38,48); Hit("MenuVehicleNext",500,161,42,48);
        Hit("GarageCard",60,119,400,124); Hit("TrackCard",60,729,428,47);
        Hit("MenuTrackPrev",505,735,41,40); Hit("MenuTrackNext",547,735,42,40);
        Hit("MenuVariationPrev",184,777,110,42); Hit("MenuVariationNext",295,777,108,42);
        Hit("MenuMapViewPrev",404,777,97,42); Hit("MenuMapViewNext",502,777,102,42);
    }
    else if (Garage)
    {
        for (int I=0;I<TourMenu::Vehicles().Num();++I)
            Hit(FName(*FString::Printf(TEXT("VehicleCard%d"),I)),70+269*I,739,261,74);
        Hit("Details",470,840,277,42);
    }
    else
    {
        for (int I=0;I<3;++I)
        {
            Hit(FName(*FString::Printf(TEXT("View%d"),I)),88+120*I,658,118,51);
            Hit(FName(*FString::Printf(TEXT("RaceMode%d"),I)),72+174*I,741,170,70);
        }
        Hit("Details",462,658,200,51);
    }
}

bool ATourDisplay::HandleSettingsClick(ATourDriver& Car,APlayerController* PC)
{
    using namespace TourUI;
    using namespace TourSettings;
    float X,Y;
    int W,H;
    PC->GetViewportSize(W,H);
    if (!PC->GetMousePosition(X,Y) || !W || !H) return false;
    const float S=FMath::Min(W/1600.f,H/900.f);
    X=(X-W*.5f)/S+800;
    Y=(Y-H*.5f)/S+450;
    auto& M=Car.SettingsMenu;
    if (X>=1370 && Y>=840 && Y<=882) { Car.CloseSettings(); return false; }
    if (M.bDirty && ApplyBtn.Contains(V(X,Y))) { Car.SaveAndApplySettings(); return false; }
    if (Y>=25 && Y<=91 && Car.IsInMenu())
    {
        if (X>=470 && X<610) { Car.CloseSettings(); Car.FinishMenuPage(true); return false; }
        if (X>=620 && X<760) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(TourMenu::EPage::Vehicle); return false; }
        if (X>=770 && X<910) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(TourMenu::EPage::Track); return false; }
    }
    if (Y>=226 && Y<291)
    {
        for (int I=0;I<7;++I)
            if (FMath::Abs(X-Categories[I])<(I==2?120:90)) M.MoveCategory(I-M.Category);
        return false;
    }
    if (M.Category==int(ECategory::CameraDisplay))
    {
        for (int T=0;T<4;++T)
        {
            if (UpscaleTiles[T].Contains(V(X,Y)))
            {
                Car.ApplyUpscalingQuickControl(UpscaleIds[T],1);
                return false;
            }
        }
    }
    if (X<96 || X>936 || Y<315 || Y>=779) return false;
    const int Row=FirstRow(M)+int((Y-315)/58);
    if (Row>=M.RowCount()) return false;
    M.MoveSelection(Row-M.Selection);
    const auto* Def=FindOption(M.SelectedId());
    if (!Def) return false;
    if (Def->Kind==EOptionKind::Choice || Def->Kind==EOptionKind::Slider)
    {
        Car.AdjustSettingsDraft(Def->Id,X<750?-1:1);
        return false;
    }
    return true;
}
